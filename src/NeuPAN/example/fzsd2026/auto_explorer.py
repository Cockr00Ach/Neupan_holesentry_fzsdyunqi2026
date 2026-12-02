#!/usr/bin/env python3
"""Autonomous explorer for a RoboMaster sentry (ROS 2 Humble).

The blue cars in the arena use this node: it ray-casts the lidar into a log-odds
occupancy map, picks reachable frontier goals, plans an A* path on the rolling
obstacle grid and follows it with a small omni pure-pursuit controller.  The red
NeuPAN car then sees the blue cars as genuinely moving obstacles.

Run one instance per robot, e.g.::

    python3 auto_explorer.py --ros-args -r __ns:=/blue_standard_robot1 \
        --params-file explorer_params.yaml -p robot_ns:=blue_standard_robot1

It is deliberately a plain script (no colcon package), like the NeuPAN bridge.
"""
import math
import os
import random
import sys
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy,
)
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseStamped
from rmoss_interfaces.msg import ChassisCmd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'web'))

from local_grid import LocalGrid          # noqa: E402
from map_builder import GridMapper        # noqa: E402


def decode_xyz(msg):
    """PointCloud2 -> (N, 3) float32 array of x/y/z."""
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0 or not msg.data:
        return None
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        return None
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if raw.size < n * msg.point_step:
        n = raw.size // msg.point_step
        raw = raw[:n * msg.point_step]
    rows = raw.reshape(n, msg.point_step)
    xyz = np.empty((n, 3), dtype=np.float32)
    for i, name in enumerate(('x', 'y', 'z')):
        off = fields[name].offset
        xyz[:, i] = np.frombuffer(rows[:, off:off + 4].tobytes(), dtype=np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.z * q.z + q.y * q.y))


def yaw_quat(yaw):
    q = [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]
    return q


class Explorer(Node):
    def __init__(self):
        super().__init__('auto_explorer')

        # ---- parameters -------------------------------------------------- #
        p = self.declare_parameter
        p('robot_ns', 'blue_standard_robot1')
        p('odom_topic', '')
        p('points_topic', '')
        p('map_min_x', -20.0)
        p('map_max_x', 20.0)
        p('map_min_y', -15.0)
        p('map_max_y', 15.0)
        p('map_resolution', 0.15)
        # Optional exploration region (blue1/blue2 split the arena in run_sim.sh).
        p('region_min_x', -20.0)
        p('region_max_x', 20.0)
        p('region_min_y', -15.0)
        p('region_max_y', 15.0)
        p('local_grid_size', 50.0)
        p('local_grid_resolution', 0.1)
        p('inflation_radius', 0.45)
        p('lidar_height', 0.45)
        p('ground_clearance', 0.06)
        p('max_range', 15.0)
        p('max_points', 350)
        p('max_linear', 0.8)
        p('cmd_filter_tau', 0.15)     # first-order command filter [s]
        p('max_accel', 1.2)           # command acceleration limit [m/s^2]
        p('car_like', True)           # forward + steer (stable) instead of pure lateral
        p('max_angular', 1.5)         # rad/s
        p('yaw_gain', 1.8)
        p('goal_tolerance', 0.6)
        p('lookahead', 0.8)
        p('goal_timeout', 25.0)
        p('peer_clearance', 2.0)
        p('peer_odom_topics', [
            '/red_standard_robot1/chassis_odometry_gt',
            '/blue_standard_robot1/chassis_odometry_gt',
            '/blue_standard_robot2/chassis_odometry_gt',
        ])
        # flat [x0, y0, x1, y1, ...]: ROS 2 parameters do not support nested arrays
        p('patrol', [15.0, 0.0, 5.0, 0.0, -5.0, 5.0,
                     -15.0, 0.0, 0.0, -8.0, 15.0, 8.0])

        self.robot_ns = str(self.get_parameter('robot_ns').value).strip('/')
        self.odom_topic = str(self.get_parameter('odom_topic').value) or \
            f'/{self.robot_ns}/chassis_odometry_gt'
        self.points_topic = str(self.get_parameter('points_topic').value) or \
            f'/{self.robot_ns}/livox/lidar'
        self.map_min_x = float(self.get_parameter('map_min_x').value)
        self.map_max_x = float(self.get_parameter('map_max_x').value)
        self.map_min_y = float(self.get_parameter('map_min_y').value)
        self.map_max_y = float(self.get_parameter('map_max_y').value)
        self.map_resolution = float(self.get_parameter('map_resolution').value)
        self.region_min_x = float(self.get_parameter('region_min_x').value)
        self.region_max_x = float(self.get_parameter('region_max_x').value)
        self.region_min_y = float(self.get_parameter('region_min_y').value)
        self.region_max_y = float(self.get_parameter('region_max_y').value)
        self.grid_size = float(self.get_parameter('local_grid_size').value)
        self.grid_resolution = float(self.get_parameter('local_grid_resolution').value)
        self.inflation = float(self.get_parameter('inflation_radius').value)
        self.lidar_height = float(self.get_parameter('lidar_height').value)
        self.ground_clearance = float(self.get_parameter('ground_clearance').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.cmd_filter_tau = float(self.get_parameter('cmd_filter_tau').value)
        self.max_accel = float(self.get_parameter('max_accel').value)
        self.car_like = bool(self.get_parameter('car_like').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.yaw_gain = float(self.get_parameter('yaw_gain').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout').value)
        self.peer_clearance = float(self.get_parameter('peer_clearance').value)
        self.peer_topics = list(self.get_parameter('peer_odom_topics').value or [])
        raw_patrol = [float(v) for v in (self.get_parameter('patrol').value or [])]
        self.patrol = [(raw_patrol[i], raw_patrol[i + 1])
                       for i in range(0, len(raw_patrol) - 1, 2)]

        random.seed(sum(ord(c) for c in self.robot_ns) * 7919 + 17)

        # ---- state -------------------------------------------------------- #
        self.robot_state = None       # (x, y, yaw) world
        self.robot_speed = 0.0
        self.obstacle_points = None   # (3, N) ground frame / world
        self.lidar_height_est = None
        self.peers = {}
        self.path = None
        self.goal = None
        self.goal_time = 0.0
        self.goal_index = 0
        self.pose_history = deque()
        self.last_cmd = (0.0, 0.0)
        self.filtered_cmd = np.zeros(2)
        self.filtered_wz = 0.0
        self.last_cmd_time = 0.0
        self.reverse_until = 0.0
        self.last_log = 0.0

        self.local_grid = LocalGrid(
            resolution=self.grid_resolution,
            size=(self.grid_size, self.grid_size),
            center=(0.0, 0.0),
            decay=6.0,
        )
        self.mapper = GridMapper(
            resolution=self.map_resolution,
            size=(self.map_max_x - self.map_min_x,
                  self.map_max_y - self.map_min_y),
            center=((self.map_min_x + self.map_max_x) / 2.0,
                    (self.map_min_y + self.map_max_y) / 2.0),
        )

        # ---- ROS interfaces ---------------------------------------------- #
        cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.create_subscription(PointCloud2, self.points_topic,
                                 self.pointcloud_cb, cloud_qos)
        for topic in self.peer_topics:
            if topic.rstrip('/').endswith('/' + self.robot_ns + '/chassis_odometry_gt'):
                continue
            self.create_subscription(
                Odometry, topic,
                lambda msg, t=topic: self.peer_cb(msg, t), 10)

        self.cmd_pub = self.create_publisher(
            ChassisCmd, f'/{self.robot_ns}/robot_base/chassis_cmd', 10)
        self.goal_pub = self.create_publisher(
            PoseStamped, f'/{self.robot_ns}/explore_goal', 10)
        self.map_pub = self.create_publisher(
            OccupancyGrid, f'/{self.robot_ns}/explore_map', 2)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.map_timer = self.create_timer(1.0, self.publish_map)
        self.get_logger().info(
            f'explorer ready: ns={self.robot_ns} odom={self.odom_topic} '
            f'cloud={self.points_topic}')

    # ------------------------------------------------------------------ #
    # Inputs
    # ------------------------------------------------------------------ #
    def odom_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = quat_to_yaw(q)
        self.robot_state = (p.position.x, p.position.y, yaw)
        tw = msg.twist.twist.linear
        self.robot_speed = math.hypot(tw.x, tw.y)
        self.pose_history.append((time.time(), p.position.x, p.position.y))
        while self.pose_history and time.time() - self.pose_history[0][0] > 2.0:
            self.pose_history.popleft()

    def peer_cb(self, msg, topic):
        p = msg.pose.pose.position
        self.peers[topic] = (p.x, p.y)

    def pointcloud_cb(self, msg):
        if self.robot_state is None:
            return
        pts = decode_xyz(msg)
        if pts is None or len(pts) < 5:
            return
        points = pts.T.astype(np.float64)   # (3, N), lidar frame

        if self.lidar_height <= 0.0:
            est = -float(np.percentile(points[2, :], 0.5))
            if 0.05 < est < 2.0:
                self.lidar_height_est = est if self.lidar_height_est is None else \
                    0.95 * self.lidar_height_est + 0.05 * est
                self.lidar_height = self.lidar_height_est
            else:
                return

        x, y, yaw = self.robot_state
        c, s = math.cos(yaw), math.sin(yaw)
        w = self.lidar_height + points[2, :]
        rng = np.hypot(points[0, :], points[1, :])
        px = c * points[0, :] - s * points[1, :] + x
        py = s * points[0, :] + c * points[1, :] + y
        keep = (w >= self.ground_clearance) & (rng <= self.max_range)
        # self filter: the robot's own body returns points
        in_box = ((np.abs(px - x) <= 0.6 / 2 + 0.1)
                  & (np.abs(py - y) <= 0.5 / 2 + 0.1)
                  & (w <= 0.65))
        keep &= ~in_box
        if keep.sum() < 5:
            self.obstacle_points = None
            return
        cloud = np.vstack([px[keep], py[keep], w[keep]])
        if cloud.shape[1] > self.max_points:
            stride = int(math.ceil(cloud.shape[1] / self.max_points))
            cloud = cloud[:, ::stride]
        self.obstacle_points = cloud

        self.local_grid.update(cloud, time.time())
        self.mapper.update(cloud[0:2, :].T, (x, y), samples=45, min_range=0.25)

    # ------------------------------------------------------------------ #
    # Goal selection
    # ------------------------------------------------------------------ #
    def _world_cell(self, gx, gy):
        return self.mapper.cell_to_world(int(gx), int(gy))

    def _frontier_goals(self):
        known = self.mapper.known()
        occ = self.mapper.occupied()
        free = known & ~occ
        unknown = ~known
        nb = np.zeros_like(unknown)
        nb[1:, :] |= unknown[:-1, :]
        nb[:-1, :] |= unknown[1:, :]
        nb[:, 1:] |= unknown[:, :-1]
        nb[:, :-1] |= unknown[:, 1:]
        frontier = free & nb
        ys, xs = np.nonzero(frontier)
        if len(xs) == 0:
            return []
        rx, ry = self.robot_state[0], self.robot_state[1]
        pts = [self._world_cell(gx, gy) for gx, gy in zip(xs, ys)]
        pts = [(p[0], p[1], math.hypot(p[0] - rx, p[1] - ry)) for p in pts]
        pts.sort(key=lambda q: q[2])
        # thin out neighbouring cells: keep a handful per area
        out = []
        for x, y, d in pts:
            if d < 1.0 or d > 14.0:
                continue
            if not self._in_region(x, y):
                continue
            if any(math.hypot(x - ox, y - oy) < 1.0 for ox, oy, _ in out):
                continue
            out.append((x, y, d))
            if len(out) >= 35:
                break
        return out

    def _near_peer(self, x, y):
        for px, py in self.peers.values():
            if math.hypot(x - px, y - py) < self.peer_clearance:
                return True
        return False

    def _in_region(self, x, y):
        return (self.region_min_x <= x <= self.region_max_x
                and self.region_min_y <= y <= self.region_max_y)

    def _smooth_path(self, path, iterations=2, spacing=0.30):
        """Chaikin-smooth and decimate the grid A* polyline (removes zig-zag)."""
        if not path or len(path) < 3:
            return path
        pts = [(float(p[0]), float(p[1])) for p in path]
        for _ in range(iterations):
            new = [pts[0]]
            for a, b in zip(pts[:-1], pts[1:]):
                new.append((0.75 * a[0] + 0.25 * b[0],
                            0.75 * a[1] + 0.25 * b[1]))
                new.append((0.25 * a[0] + 0.75 * b[0],
                            0.25 * a[1] + 0.75 * b[1]))
            new.append(pts[-1])
            pts = new
        kept = [pts[0]]
        for p in pts[1:-1]:
            if math.hypot(p[0] - kept[-1][0], p[1] - kept[-1][1]) >= spacing:
                kept.append(p)
        if math.hypot(pts[-1][0] - kept[-1][0], pts[-1][1] - kept[-1][1]) > 1e-3:
            kept.append(pts[-1])
        return [[x, y, 0.0] for x, y in kept]

    def _plan_goal(self, gx, gy):
        if not self._in_region(gx, gy):
            return None
        if self._near_peer(gx, gy):
            return None
        if not (self.map_min_x <= gx <= self.map_max_x
                and self.map_min_y <= gy <= self.map_max_y):
            return None
        path = self.local_grid.plan(self.robot_state[:2], (gx, gy), self.inflation)
        return self._smooth_path(path)

    def _pick_goal(self):
        self.path = None
        self.goal = None
        candidates = self._frontier_goals()
        for gx, gy, _d in candidates:
            path = self._plan_goal(gx, gy)
            if path and len(path) >= 2:
                self._set_goal(gx, gy, path)
                return True

        # no frontier reachable: random known-free cell, then patrol waypoints
        free = np.argwhere(self.mapper.known() & ~self.mapper.occupied())
        if len(free):
            rng = random.Random(int(time.time() * 1000) ^ len(free))
            for _ in range(60):
                gy, gx = free[rng.randrange(len(free))]
                gx, gy = self._world_cell(gx, gy)
                d = math.hypot(gx - self.robot_state[0], gy - self.robot_state[1])
                if d < 3.0 or d > 14.0:
                    continue
                path = self._plan_goal(gx, gy)
                if path and len(path) >= 2:
                    self._set_goal(gx, gy, path)
                    return True
        if self.patrol:
            for _ in range(len(self.patrol)):
                self.goal_index = (self.goal_index + 1) % len(self.patrol)
                gx, gy = self.patrol[self.goal_index]
                path = self._plan_goal(gx, gy)
                if path and len(path) >= 2:
                    self._set_goal(gx, gy, path)
                    return True
        return False

    def _set_goal(self, gx, gy, path):
        self.goal = (gx, gy)
        self.path = path
        self.goal_time = time.time()
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(gx)
        msg.pose.position.y = float(gy)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.get_logger().info(
            f'explore goal ({gx:.2f}, {gy:.2f}), {len(path)} waypoints')

    # ------------------------------------------------------------------ #
    # Control
    # ------------------------------------------------------------------ #
    def _peer_repulsion(self):
        """Away-from-peer world velocity and the nearest peer distance."""
        x, y, _ = self.robot_state
        rx = ry = 0.0
        nearest = float('inf')
        for px, py in self.peers.values():
            d = math.hypot(x - px, y - py)
            nearest = min(nearest, d)
            if 1e-3 < d < self.peer_clearance:
                w = (self.peer_clearance - d) / self.peer_clearance
                rx += (x - px) / d * w
                ry += (y - py) / d * w
        return rx, ry, nearest

    def _min_obstacle_distance(self):
        if self.obstacle_points is None or self.obstacle_points.shape[1] == 0:
            return float('inf')
        x, y, _ = self.robot_state
        return float(np.min(np.hypot(self.obstacle_points[0, :] - x,
                                     self.obstacle_points[1, :] - y)))

    def _smooth(self, vx, vy):
        """First-order filter + acceleration limit (raw pursuit targets are jerky)."""
        now = time.time()
        dt = 0.05 if self.last_cmd_time <= 0.0 else \
            min(0.1, max(1e-3, now - self.last_cmd_time))
        raw = np.array([vx, vy], dtype=float)
        tau = max(0.0, self.cmd_filter_tau)
        alpha = 1.0 if tau <= 0.0 else dt / (tau + dt)
        target = self.filtered_cmd + alpha * (raw - self.filtered_cmd)
        delta = target - self.filtered_cmd
        cap = max(0.0, self.max_accel) * dt
        norm = float(np.linalg.norm(delta))
        if cap > 0.0 and norm > cap:
            delta *= cap / norm
        self.filtered_cmd = self.filtered_cmd + delta
        self.last_cmd_time = now
        return float(self.filtered_cmd[0]), float(self.filtered_cmd[1])

    def _publish(self, vx, vy, wz=0.0):
        vx, vy = self._smooth(vx, vy)
        now = time.time()
        dt = 0.05 if self.last_cmd_time <= 0.0 else \
            min(0.1, max(1e-3, now - self.last_cmd_time))
        alpha = 1.0 if self.cmd_filter_tau <= 0.0 else \
            dt / (self.cmd_filter_tau + dt)
        prev_wz = self.filtered_wz
        self.filtered_wz += alpha * (wz - prev_wz)
        delta = self.filtered_wz - prev_wz
        cap = 3.0 * dt
        if abs(delta) > cap:
            self.filtered_wz = prev_wz + math.copysign(cap, delta)
        cmd = ChassisCmd()
        cmd.type = ChassisCmd.VELOCITY
        cmd.twist.linear.x = vx
        cmd.twist.linear.y = vy
        cmd.twist.angular.z = float(self.filtered_wz)
        self.cmd_pub.publish(cmd)
        self.last_cmd = (vx, vy)

    def _zero(self):
        self.filtered_cmd = np.zeros(2)
        self.filtered_wz = 0.0
        self.last_cmd_time = 0.0
        cmd = ChassisCmd()
        cmd.type = ChassisCmd.VELOCITY
        self.cmd_pub.publish(cmd)
        self.last_cmd = (0.0, 0.0)

    def control_loop(self):
        if self.robot_state is None:
            return
        now = time.time()

        if now < self.reverse_until:
            # back out of a corner for a moment
            self._publish(-0.35, 0.0)
            return

        if self.path is None or (now - self.goal_time) > self.goal_timeout:
            if not self._pick_goal():
                self._zero()
                return

        x, y, yaw = self.robot_state
        gx, gy = self.goal
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < self.goal_tolerance:
            self.path = None
            self.goal = None
            self._zero()
            return

        # close-range safety: never keep pushing into a pillar/peer (this is what
        # tipped a blue car in the first dynamic-arena run)
        md_safety = self._min_obstacle_distance()
        if md_safety < 0.6:
            self.path = None
            self.goal = None
            self.reverse_until = now + 0.4
            self._zero()
            return

        # pure pursuit on the A* polyline
        target = self.path[-1]
        for px, py, *_ in self.path:
            if math.hypot(px - x, py - y) >= self.lookahead:
                target = (px, py)
                break
        dx, dy = target[0] - x, target[1] - y
        d = math.hypot(dx, dy)
        if d < 1e-3:
            self._zero()
            return
        speed = self.max_linear
        md = self._min_obstacle_distance()
        if md < 0.8:
            speed *= max(0.25, min(1.0, md / 0.8))
        if dist_goal < 1.5:
            speed = min(speed, max(0.15, 0.9 * dist_goal))
        wx, wy = speed * dx / d, speed * dy / d

        # keep distance from the other sentries (red included).  The region split
        # already separates the two blue cars, this is the close-range safety net.
        rep_x, rep_y, nearest_peer = self._peer_repulsion()
        if nearest_peer < 0.9:
            self.path = None
            self.goal = None
        wx += rep_x * self.max_linear
        wy += rep_y * self.max_linear
        wnorm = math.hypot(wx, wy)
        if wnorm > self.max_linear and wnorm > 1e-6:
            wx *= self.max_linear / wnorm
            wy *= self.max_linear / wnorm

        if self.car_like:
            # forward + steer: the mecanum chassis is much harder to tip than with
            # a pure lateral (vy) command, and it looks like a real sentry driving
            desired_yaw = math.atan2(wy, wx)
            err = math.atan2(math.sin(desired_yaw - yaw),
                             math.cos(desired_yaw - yaw))
            if abs(err) > 1.0:
                speed = min(speed, 0.20)
            else:
                speed *= max(0.35, 1.0 - 0.5 * abs(err))
            vx = speed
            vy = 0.0
            wz = max(-self.max_angular, min(self.max_angular, self.yaw_gain * err))
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            vx = c * wx + s * wy
            vy = -s * wx + c * wy
            wz = 0.0

        # no progress -> back out and choose another goal
        if len(self.pose_history) >= 2:
            t0, x0, y0 = self.pose_history[0]
            if (now - t0) > 1.2 and math.hypot(x - x0, y - y0) < 0.05 \
                    and math.hypot(*self.last_cmd) > 0.2:
                self.get_logger().warn('no progress; reversing and replanning')
                self.reverse_until = now + 0.5
                self.path = None
                self.goal = None
                self.pose_history.clear()
                self._zero()
                return

        self._publish(vx, vy, wz)

        if now - self.last_log > 3.0:
            self.last_log = now
            self.get_logger().info(
                f'pose=({x:.2f},{y:.2f}) goal=({gx:.2f},{gy:.2f}) '
                f'cmd=({vx:.2f},{vy:.2f},{wz:.2f}) min_d={md:.2f} '
                f'frontier/steps={len(self.path)}')

    def publish_map(self):
        if self.mapper.updates == 0:
            return
        msg = self.mapper.to_nav_msgs('map', self.get_clock().now().to_msg())
        self.map_pub.publish(msg)


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._zero()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
