#!/usr/bin/env python3
"""Accumulate classified, directly observed endpoints into an online 2D map.

The bridge publishes ``/neupan_mapping_observations`` in the map frame. Each
PointCloud2 point has xyz plus float32 ``evidence``: 0 is a confirmed ground
endpoint, 1 an obstacle endpoint. Both classes belong to the same sensor frame;
occupied endpoints take priority. A sloping 3D ray is never projected into a
free ground corridor, because it may pass above a lower obstacle.

The planar-scan ``GridMapper.update`` primitive remains available for explicit
2D scans. The ROS node exclusively consumes classified endpoints and never
falls back to carving free space from the visualisation obstacle cloud.

Outputs

    /neupan_map           nav_msgs/OccupancyGrid   live map (also usable by RViz/nav2)
    /neupan_save_map      std_msgs/String          save request: payload = file prefix
    /neupan_reset_map     std_msgs/Empty           clear the map

    docs/…/map/<prefix>.pgm/.yaml                  map_server format, loadable by
                                                   global_planner.py (use_global_planner)

    python3 web/map_builder.py                       # together with run_sim.sh
    ros2 topic pub --once /neupan_save_map std_msgs/msg/String "{data: 'map/rmul_2025_slam'}"
"""
import argparse
import array
import os
import tempfile

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty, String

L_OCC = 0.85          # log-odds increment for a hit
L_FREE = -0.40        # log-odds increment for a seen-through cell
L_MIN, L_MAX = -4.0, 4.0
OCC_THRESHOLD = 0.6   # log-odds above this = occupied
FREE_THRESHOLD = -0.6


def decode_xyz(msg: PointCloud2):
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0 or not msg.data:
        return None
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        return None
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if raw.size < n * msg.point_step:
        n = raw.size // msg.point_step
        if n <= 0:
            return None
        raw = raw[:n * msg.point_step]
    rows = raw.reshape(n, msg.point_step)
    xyz = np.empty((n, 3), dtype=np.float32)
    for i, name in enumerate(('x', 'y', 'z')):
        off = fields[name].offset
        xyz[:, i] = np.frombuffer(rows[:, off:off + 4].tobytes(), dtype=np.float32)
    finite = np.isfinite(xyz).all(axis=1)
    return xyz[finite]


def decode_observations(msg: PointCloud2):
    """Decode an atomic classified cloud, respecting field/point/row layouts.

    Unknown labels and nonfinite coordinates are not evidence. Malformed or
    unclassified clouds return None instead of silently treating them as free.
    """
    width, height = int(msg.width), int(msg.height)
    point_step = int(msg.point_step)
    if width <= 0 or height <= 0 or point_step <= 0 or not msg.data:
        return None
    fields = {field.name: field for field in msg.fields}
    names = ('x', 'y', 'z', 'evidence')
    if not all(name in fields for name in names):
        return None
    for name in names:
        field = fields[name]
        if (field.datatype != PointField.FLOAT32 or field.count != 1
                or field.offset < 0 or field.offset + 4 > point_step):
            return None
    row_step = int(msg.row_step)
    if row_step < width * point_step:
        return None
    raw = bytes(msg.data)
    if len(raw) < (height - 1) * row_step + width * point_step:
        return None
    dtype = np.dtype({
        'names': names,
        'formats': [('>f4' if msg.is_bigendian else '<f4')] * len(names),
        'offsets': [fields[name].offset for name in names],
        'itemsize': point_step,
    })
    structured = np.ndarray((height, width), dtype=dtype, buffer=raw,
                            strides=(row_step, point_step))
    values = np.column_stack([structured[name].reshape(-1) for name in names])
    valid = np.isfinite(values).all(axis=1)
    occupied = valid & (values[:, 3] == 1.)
    free = valid & (values[:, 3] == 0.)
    return values[occupied, :3], values[free, :3]


class GridMapper:
    """Log-odds grid with endpoint fusion and an explicit planar-scan helper."""

    def __init__(self, resolution=0.05, size=(24.0, 24.0), center=(0.0, -1.0),
                 obstacle_confirmations=1, obstacle_confirmation_window=0.,
                 obstacle_confirmation_radius=0.):
        self.resolution = float(resolution)
        self.width = int(round(size[0] / self.resolution))
        self.height = int(round(size[1] / self.resolution))
        self.origin = np.array([center[0] - size[0] / 2.0,
                                center[1] - size[1] / 2.0], dtype=float)
        self.logodds = np.zeros((self.height, self.width), dtype=np.float32)
        self.obstacle_confirmations = int(obstacle_confirmations)
        if not 1 <= self.obstacle_confirmations <= 100:
            raise ValueError('obstacle_confirmations must be between 1 and 100')
        self.hit_counts = np.zeros_like(self.logodds, dtype=np.uint16)
        self.obstacle_confirmation_window = float(obstacle_confirmation_window)
        self.obstacle_confirmation_radius = float(obstacle_confirmation_radius)
        if not np.isfinite(self.obstacle_confirmation_window) or self.obstacle_confirmation_window < 0.:
            raise ValueError('obstacle_confirmation_window must be finite and nonnegative')
        if not np.isfinite(self.obstacle_confirmation_radius) or self.obstacle_confirmation_radius < 0.:
            raise ValueError('obstacle_confirmation_radius must be finite and nonnegative')
        self.first_hit = np.full_like(self.logodds, -np.inf, dtype=np.float64)
        self.last_evidence_stamp = None
        self.updates = 0

    # geometry ---------------------------------------------------------- #
    def world_to_cell(self, xy):
        gx = np.floor((xy[..., 0] - self.origin[0]) / self.resolution).astype(np.int64)
        gy = np.floor((xy[..., 1] - self.origin[1]) / self.resolution).astype(np.int64)
        return gx, gy

    def cell_to_world(self, gx, gy):
        return (self.origin[0] + (gx + 0.5) * self.resolution,
                self.origin[1] + (gy + 0.5) * self.resolution)

    # update ------------------------------------------------------------ #
    def update_observations(self, occupied_points, free_points, stamp=None, confirmation_center=None):
        """Fuse only measured endpoints, with one increment per cell/frame.

        The input classes must share a sensor frame. The bridge is responsible
        for distinguishing floor from obstacles; this function neither infers
        free rays nor fills unknown gaps between measured cells.
        """
        if self.obstacle_confirmation_window:
            if stamp is None or not np.isfinite(stamp):
                raise ValueError('timed obstacle confirmation requires a finite source stamp')
            if self.last_evidence_stamp is not None and stamp < self.last_evidence_stamp:
                pending = ((self.hit_counts < self.obstacle_confirmations)
                           & np.isfinite(self.first_hit))
                self.hit_counts[pending] = 0
                self.logodds[pending] = np.minimum(self.logodds[pending], 0.)
                self.first_hit.fill(-np.inf)
            self.last_evidence_stamp = stamp
            if self.obstacle_confirmation_radius and (confirmation_center is None
                    or np.asarray(confirmation_center).shape != (2,)
                    or not np.isfinite(confirmation_center).all()):
                raise ValueError('local timed confirmation requires the robot center')

        def ids(points):
            if points is None or len(points) == 0:
                return np.empty(0, dtype=np.int64)
            values = np.asarray(points, dtype=np.float64)
            if values.ndim != 2 or values.shape[1] < 2:
                raise ValueError('observations must have shape (N, 2+)')
            values = values[np.isfinite(values).all(axis=1)]
            gx, gy = self.world_to_cell(values[:, :2])
            valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            return np.unique(gy[valid] * self.width + gx[valid])

        occupied_ids, free_ids = ids(occupied_points), ids(free_points)
        if not len(occupied_ids) and not len(free_ids):
            return
        free_ids = np.setdiff1d(free_ids, occupied_ids, assume_unique=True)
        flat = self.logodds.ravel()
        hits = self.hit_counts.ravel()
        first = self.first_hit.ravel()
        timed_ids = occupied_ids
        if self.obstacle_confirmation_window and self.obstacle_confirmation_radius:
            x, y = self.cell_to_world(occupied_ids % self.width, occupied_ids // self.width)
            near = ((x-confirmation_center[0])**2+(y-confirmation_center[1])**2
                    <= self.obstacle_confirmation_radius**2)
            timed_ids = occupied_ids[near]
        if self.obstacle_confirmation_window:
            expired = timed_ids[(hits[timed_ids] < self.obstacle_confirmations)
                & (stamp-first[timed_ids] > self.obstacle_confirmation_window)]
            hits[expired] = 0
            flat[expired] = np.minimum(flat[expired], 0.)
            starting = timed_ids[hits[timed_ids] == 0]
            first[starting] = stamp
        flat[free_ids] += L_FREE
        flat[occupied_ids] += L_OCC
        hits[free_ids] = 0
        first[free_ids] = -np.inf
        hits[occupied_ids] = np.minimum(hits[occupied_ids].astype(np.uint32)+1, 65535)
        if self.obstacle_confirmation_window:
            # Fresh consistent obstacle observations supersede old free space.
            # Confirmed map objects remain until directly observed free again;
            # only sparse, UNCONFIRMED evidence expires between isolated hits.
            confirmed = timed_ids[hits[timed_ids] >= self.obstacle_confirmations]
            flat[confirmed] = np.maximum(flat[confirmed], L_OCC)
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)
        self.updates += 1

    def update(self, points, origin_xy, samples=60, min_range=0.25):
        """Fuse an explicitly planar scan using its nearest 2D returns.

        This compatibility primitive is not used by the ROS 3D mapper: a high
        ray passing over a low obstacle cannot establish free ground below it.
        Each cell receives at most one free/hit update per frame, with endpoints
        taking precedence.

        ``samples`` remains a minimum sample count for callers; longer rays are
        sampled more densely so adjacent samples are at most half a cell apart.
        """
        if points is None or len(points) == 0:
            return
        origin = np.asarray(origin_xy, dtype=np.float64).reshape(2)
        if not np.isfinite(origin).all():
            return
        values = np.asarray(points, dtype=np.float64)
        pts = values[:, :2]
        delta = pts - origin
        dist = np.hypot(delta[:, 0], delta[:, 1])
        keep = np.isfinite(values).all(axis=1) & np.isfinite(dist) & (dist > min_range)
        if not np.any(keep):
            return
        pts, delta, dist = pts[keep], delta[keep], dist[keep]

        bins = np.floor(np.mod(np.arctan2(delta[:, 1], delta[:, 0]), 2. * np.pi)
                        * (720. / (2. * np.pi))).astype(np.int64) % 720
        order = np.argsort(dist, kind='stable')
        _, first = np.unique(bins[order], return_index=True)
        nearest = order[first]
        direction = delta[nearest] / dist[nearest, None]

        # Clip each ray to the map before allocating samples, including rays
        # whose sensor origin or endpoint is outside the map.
        lower = self.origin - origin
        upper = lower + self.resolution * np.array([self.width, self.height])
        ta = np.divide(lower, direction, out=np.full_like(direction, -np.inf),
                       where=np.abs(direction) > 1e-12)
        tb = np.divide(upper, direction, out=np.full_like(direction, np.inf),
                       where=np.abs(direction) > 1e-12)
        start = np.maximum(float(min_range), np.minimum(ta, tb).max(axis=1))
        end = np.minimum(dist[nearest], np.maximum(ta, tb).min(axis=1))
        parallel_outside = ((np.abs(direction) <= 1e-12)
                            & ((lower > 0.) | (upper < 0.))).any(axis=1)
        visible = (end > start) & ~parallel_outside
        direction, start, end = direction[visible], start[visible], end[visible]

        # A frame-sized bitmap deduplicates in linear time without sorting the
        # hundreds of thousands of samples produced by long dense scans.
        free_cells = np.zeros(self.logodds.size, dtype=bool)
        if len(start):
            count = np.maximum(max(1, int(samples)),
                               np.ceil((end - start) / (self.resolution * .5)).astype(np.int64))
            ray = np.repeat(np.arange(len(count)), count)
            offsets = np.repeat(np.r_[0, np.cumsum(count)[:-1]], count)
            sample = np.arange(int(count.sum())) - offsets
            along = start[ray] + (sample + .5) * (end[ray] - start[ray]) / count[ray]
            xy = origin + direction[ray] * along[:, None]
            gx, gy = self.world_to_cell(xy)
            valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            free_cells[gy[valid] * self.width + gx[valid]] = True

        # All observed endpoints count once; none is cleared by another ray in
        # this frame, including vertical returns and neighbouring azimuth bins.
        ex, ey = self.world_to_cell(pts)
        ok = (ex >= 0) & (ex < self.width) & (ey >= 0) & (ey < self.height)
        occupied_ids = np.unique(ey[ok] * self.width + ex[ok])
        free_cells[occupied_ids] = False
        flat = self.logodds.ravel()
        flat[free_cells] += L_FREE
        flat[occupied_ids] += L_OCC
        hits = self.hit_counts.ravel()
        hits[free_cells] = 0
        hits[occupied_ids] = np.minimum(hits[occupied_ids].astype(np.uint32)+1, 65535)
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)
        self.updates += 1

    # queries ----------------------------------------------------------- #
    def occupied(self):
        return ((self.logodds > OCC_THRESHOLD) &
                (self.hit_counts >= self.obstacle_confirmations) if self.obstacle_confirmations > 1
                else self.logodds > OCC_THRESHOLD)

    def free(self):
        # Fresh obstacle evidence immediately revokes old free space. While
        # confirmation/log-odds are pending this cell is unknown, not drivable.
        return (self.logodds < FREE_THRESHOLD) & (self.hit_counts == 0)

    def known(self):
        return self.free() | self.occupied()

    def to_nav_msgs(self, frame_id='map', stamp=None):
        msg = OccupancyGrid()
        msg.header.frame_id = frame_id
        if stamp is not None:
            msg.header.stamp = stamp
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = float(self.origin[0])
        msg.info.origin.position.y = float(self.origin[1])
        msg.info.origin.orientation.w = 1.0
        grid = np.full((self.height, self.width), -1, dtype=np.int8)
        grid[self.free()] = 0
        grid[self.occupied()] = 100
        # OccupancyGrid rows: y increases upwards, same as our array
        # ROS accepts a typed int8 array directly. Avoid Python validation of
        # every element in the 480000-cell arena map on each publication.
        msg.data = array.array('b', grid.tobytes())
        return msg

    def save(self, prefix):
        """Write a map_server compatible .pgm/.yaml pair."""
        occ = self.occupied()
        img = np.full((self.height, self.width), 205, dtype=np.uint8)
        img[self.free()] = 254
        img[occ] = 0
        img = img[::-1, :]                     # image row 0 = max y
        directory = os.path.dirname(os.path.abspath(prefix))
        os.makedirs(directory, exist_ok=True)
        # A mode switch may stop this process.  Never leave a truncated latest
        # map in place if it happens during an automatic save.
        image_fd, image_tmp = tempfile.mkstemp(dir=directory, suffix='.pgm')
        yaml_fd, yaml_tmp = tempfile.mkstemp(dir=directory, suffix='.yaml')
        os.close(image_fd)
        try:
            Image.fromarray(img, mode='L').save(image_tmp)
            with os.fdopen(yaml_fd, 'w') as f:
                f.write(f'image: {os.path.basename(prefix)}.pgm\n')
                f.write('mode: trinary\n')
                f.write(f'resolution: {self.resolution}\n')
                f.write(f'origin: [{self.origin[0]:.3f}, {self.origin[1]:.3f}, 0.0]\n')
                f.write('negate: 0\n')
                f.write('occupied_thresh: 0.65\n')
                # 205 gray has occupancy probability .196078; it must remain
                # unknown rather than becoming free after a save/load cycle.
                f.write('free_thresh: 0.196\n')
            os.replace(image_tmp, prefix + '.pgm')
            os.replace(yaml_tmp, prefix + '.yaml')
        finally:
            for path in (image_tmp, yaml_tmp):
                if os.path.exists(path):
                    os.unlink(path)
        return prefix + '.pgm', prefix + '.yaml'


class MapBuilderNode(Node):
    def __init__(self, resolution=0.05, size=(24.0, 24.0), center=(0.0, -1.0),
                 autosave='', obstacle_confirmations=1, obstacle_confirmation_window=0.,
                 obstacle_confirmation_radius=0.):
        super().__init__('neupan_map_builder')
        self.mapper = GridMapper(resolution, size, center, obstacle_confirmations,
                                 obstacle_confirmation_window, obstacle_confirmation_radius)
        self.autosave = autosave
        self.pose = None
        self.last_cloud = None
        self.last_observation_stamp = None
        self.last_clock = None
        self.declare_parameter('map_frame', 'map')
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.cloud_period = 0.15    # use at most ~7 clouds per second
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/neupan_map', map_qos)
        self.create_subscription(PointCloud2, '/neupan_mapping_observations',
                                 self.on_observations, 10)
        self.create_subscription(Odometry, '/red_standard_robot1/chassis_odometry_gt',
                                 self.on_odom, 10)
        self.create_subscription(String, '/neupan_save_map', self.on_save, 10)
        self.create_subscription(Empty, '/neupan_reset_map', self.on_reset, 10)
        # At 1.8 m/s a 1.5 s update lags almost three metres behind the robot.
        # Publish fresh observed free space before the next frontier handoff.
        self.create_timer(.5, self.publish_map)
        if self.autosave:
            self.create_timer(20.0, self.autosave_map)
        self.get_logger().info(
            f'map builder ready: {self.mapper.width}x{self.mapper.height} cells @ '
            f'{resolution} m, origin {np.round(self.mapper.origin, 2)}; '
            'waiting for classified /neupan_mapping_observations endpoints')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def on_observations(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f'ignored mapping observations in {msg.header.frame_id!r}; '
                f'expected {self.map_frame!r}', throttle_duration_sec=10.)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if getattr(self,'last_clock',None) is not None and now<self.last_clock:
            self.last_cloud = self.last_observation_stamp = None
        self.last_clock = now
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        age = now-stamp[0]-stamp[1]*1e-9
        if age>.8 or age<-.1:
            return
        if self.last_cloud is not None and 0. <= now - self.last_cloud < self.cloud_period:
            return
        if self.last_observation_stamp is not None and stamp<=self.last_observation_stamp:
            return
        observations = decode_observations(msg)
        if observations is None:
            self.get_logger().warning('ignored unclassified or malformed mapping cloud',
                                      throttle_duration_sec=10.)
            return
        if self.mapper.obstacle_confirmation_radius and self.pose is None:
            return
        self.mapper.update_observations(*observations, stamp=stamp[0]+stamp[1]*1e-9,
                                        confirmation_center=getattr(self, 'pose', None))
        self.last_cloud, self.last_observation_stamp = now, stamp

    def publish_map(self):
        if self.last_cloud is None:
            self.get_logger().warning(
                'waiting for /neupan_mapping_observations; unknown space is retained '
                '(no 3D projected-ray fallback)', throttle_duration_sec=10.)
        msg = self.mapper.to_nav_msgs(frame_id=self.map_frame,
                                      stamp=self.get_clock().now().to_msg())
        self.map_pub.publish(msg)

    def on_save(self, msg):
        prefix = msg.data.strip() or self.autosave or 'map/neupan_slam'
        try:
            pgm, yml = self.mapper.save(prefix)
            self.get_logger().info(f'saved map: {pgm} / {yml} '
                                   f'({int(self.mapper.occupied().sum())} occupied cells)')
        except OSError as exc:
            self.get_logger().warn(f'cannot save the map: {exc}')

    def autosave_map(self):
        if self.autosave and self.pose is not None:
            self.on_save(String(data=self.autosave))

    def on_reset(self, _msg):
        self.mapper = GridMapper(self.mapper.resolution,
                                 (self.mapper.width * self.mapper.resolution,
                                  self.mapper.height * self.mapper.resolution),
                                 (self.mapper.origin[0] + self.mapper.width * self.mapper.resolution / 2,
                                  self.mapper.origin[1] + self.mapper.height * self.mapper.resolution / 2),
                                 self.mapper.obstacle_confirmations,
                                 self.mapper.obstacle_confirmation_window,
                                 self.mapper.obstacle_confirmation_radius)
        self.last_cloud = self.last_observation_stamp = None
        self.last_clock = None
        self.get_logger().info('map cleared')
        self.publish_map()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--size', type=float, nargs=2, default=[24.0, 24.0])
    parser.add_argument('--center', type=float, nargs=2, default=[0.0, -1.0])
    parser.add_argument('--obstacle-confirmations', type=int, default=1)
    parser.add_argument('--obstacle-confirmation-window', type=float, default=0.)
    parser.add_argument('--obstacle-confirmation-radius', type=float, default=0.)
    parser.add_argument('--autosave', default='',
                        help='write the map here when the node is stopped (Ctrl-C)')
    args = parser.parse_args(remove_ros_args()[1:])

    rclpy.init()
    node = MapBuilderNode(args.resolution, tuple(args.size), tuple(args.center),
                          args.autosave, args.obstacle_confirmations,
                          args.obstacle_confirmation_window, args.obstacle_confirmation_radius)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if args.autosave:
            try:
                pgm, yml = node.mapper.save(args.autosave)
                print(f'[map] saved on exit: {pgm} / {yml}')
            except OSError as exc:
                print(f'[map] cannot save: {exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
