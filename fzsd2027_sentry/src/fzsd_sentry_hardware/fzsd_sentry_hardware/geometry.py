"""Rigid frame conversions and source-time interpolation, independent of ROS."""
from bisect import bisect_right
from collections import deque
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml
from lidar_geometry import sensor_to_body, body_self_mask, level_body_points, valid_sensor_returns


def vector(value, size):
    out = np.asarray(value, dtype=float).reshape(size)
    if not np.isfinite(out).all():
        raise ValueError('nonfinite vector')
    return out


def quaternion(value):
    value = vector(value, 4)
    norm = float(np.linalg.norm(value))
    if norm < 1.e-9:
        raise ValueError('zero quaternion')
    return value / norm


def transform(position=(0., 0., 0.), orientation=(0., 0., 0., 1.)):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat(quaternion(orientation)).as_matrix()
    out[:3, 3] = vector(position, 3)
    return out


def inverse(value):
    value = np.asarray(value, dtype=float).reshape(4, 4)
    out = np.eye(4)
    out[:3, :3] = value[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ value[:3, 3]
    return out


def yaw(value):
    rotation = np.asarray(value)[:3, :3]
    return math.atan2(rotation[1, 0], rotation[0, 0])


def planar_transform(value):
    x, y, angle = vector(value, 3)
    return transform((x, y, 0.), Rotation.from_euler('z', angle).as_quat())


def align_map_pose(local_base, desired_xy_yaw):
    """Return map<-odom from a desired base XY/yaw and measured odom<-base."""
    desired = vector(desired_xy_yaw, 3)
    out = planar_transform((0., 0., desired[2] - yaw(local_base)))
    out[:2, 3] = desired[:2] - (out[:3, :3] @ local_base[:3, 3])[:2]
    return out


def fixed_mount(path, base_frame, lidar_frame):
    """Read the fixed URDF chain, so mounting TF and cloud conversion agree."""
    root = ET.parse(Path(path)).getroot()
    edges = {}
    for joint in root.findall('joint'):
        if joint.get('type') != 'fixed':
            continue
        parent, child = joint.find('parent'), joint.find('child')
        if parent is None or child is None:
            continue
        origin = joint.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        value = transform(vector(xyz, 3), Rotation.from_euler('xyz', vector(rpy, 3)).as_quat())
        edges.setdefault(parent.get('link'), []).append((child.get('link'), value))
    queue = deque([(base_frame, np.eye(4))])
    seen = set()
    while queue:
        frame, accumulated = queue.popleft()
        if frame == lidar_frame:
            return accumulated
        if frame in seen:
            continue
        seen.add(frame)
        for child, value in edges.get(frame, []):
            queue.append((child, accumulated @ value))
    raise ValueError(f'No fixed URDF chain from {base_frame} to {lidar_frame}')


def lio_extrinsic(path):
    """Point-LIO convention: p_imu = R_imu_lidar p_lidar + t_imu_lidar."""
    data = yaml.safe_load(Path(path).read_text())
    parameters = None
    for section in data.values():
        if isinstance(section, dict) and 'ros__parameters' in section:
            parameters = section['ros__parameters']
            break
    if parameters is None:
        raise ValueError('Point-LIO YAML has no ros__parameters')
    mapping = parameters.get('mapping', {})
    position = parameters.get('mapping.extrinsic_T', mapping.get('extrinsic_T'))
    rotation = parameters.get('mapping.extrinsic_R', mapping.get('extrinsic_R'))
    matrix = vector(rotation, 9).reshape(3, 3)
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1.e-6) or not np.isclose(np.linalg.det(matrix), 1., atol=1.e-6):
        raise ValueError('Point-LIO extrinsic_R must be a proper rotation')
    return transform(position, Rotation.from_matrix(matrix).as_quat())


def imu_to_base_pose(odom_imu, base_imu):
    return odom_imu @ inverse(base_imu)


def imu_to_base_twist(linear_imu, angular_imu, base_imu):
    angular = base_imu[:3, :3] @ vector(angular_imu, 3)
    linear = base_imu[:3, :3] @ vector(linear_imu, 3) - np.cross(angular, base_imu[:3, 3])
    return linear, angular


class MotionMonitor:
    """Latch implausible measured motion; never hide it by clamping the pose."""
    def __init__(self, max_speed=6., max_angular_speed=12., max_position=1000.):
        self.max_speed, self.max_angular_speed, self.max_position = max_speed, max_angular_speed, max_position
        self.previous = None
        self.fault = None

    def observe(self, stamp, pose, linear, angular):
        if self.fault: return self.fault
        if (np.linalg.norm(pose[:3,3]) > self.max_position or
                np.linalg.norm(linear) > self.max_speed or np.linalg.norm(angular) > self.max_angular_speed):
            self.fault = 'odometry_position_or_twist_limit'
        elif self.previous is not None:
            then, previous = self.previous
            dt = min(.5, max(0., stamp-then))
            distance = np.linalg.norm(pose[:3,3]-previous[:3,3])
            angle = np.linalg.norm(Rotation.from_matrix(previous[:3,:3].T@pose[:3,:3]).as_rotvec())
            if distance > .15+self.max_speed*dt:
                self.fault = 'odometry_translation_jump'
            elif angle > .10+self.max_angular_speed*dt:
                self.fault = 'odometry_rotation_jump'
        if not self.fault: self.previous = (stamp, pose.copy())
        return self.fault


def navigation_points(points_lidar, base_lidar, odom_base, cloud_height):
    """Level mounting and body roll/pitch once; the planner applies only yaw."""
    points = np.asarray(points_lidar, dtype=float).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    return level_body_points(sensor_to_body(points,base_lidar), odom_base[:3,:3], cloud_height)


def remove_self_returns(points_lidar, base_lidar, boxes, margin=.02):
    """Filter in physical chassis axes BEFORE gravity levelling, not around LiDAR.

    boxes is a flat sequence of [min_x,min_y,min_z,max_x,max_y,max_z].
    This modifies neither the raw driver topic nor the LIO input.
    """
    points = np.asarray(points_lidar, dtype=float).reshape(-1, 3)
    points = valid_sensor_returns(points)
    body = sensor_to_body(points,base_lidar)
    mask = body_self_mask(body,boxes,margin)
    return points[~mask], int(mask.sum())


def navigation_sensor_tf(odom_base, cloud_height):
    """base<-virtual sensor, matching navigation_points and RViz exactly."""
    out = np.eye(4)
    out[:3, :3] = odom_base[:3, :3].T @ planar_transform((0., 0., yaw(odom_base)))[:3, :3]
    out[:3, 3] = odom_base[:3, :3].T @ vector((0., 0., cloud_height), 3)
    return out


class PoseHistory:
    def __init__(self, seconds=20., extrapolation=.06):
        self.rows = deque()
        self.seconds = float(seconds)
        self.extrapolation = float(extrapolation)

    def add(self, stamp, pose, linear, angular):
        stamp = float(stamp)
        if not math.isfinite(stamp) or stamp <= 0.:
            raise ValueError('invalid source stamp')
        pose = np.asarray(pose, dtype=float).reshape(4, 4)
        vector(pose, 16)
        linear, angular = vector(linear, 3), vector(angular, 3)
        reset = bool(self.rows and stamp < self.rows[-1][0])
        if reset:
            self.rows.clear()
        if self.rows and stamp == self.rows[-1][0]:
            self.rows.pop()
        self.rows.append((stamp, pose.copy(), linear.copy(), angular.copy()))
        while len(self.rows) > 1 and self.rows[0][0] < stamp-self.seconds:
            self.rows.popleft()
        return reset

    def at(self, stamp):
        if not self.rows or not math.isfinite(stamp) or stamp < self.rows[0][0]-1.e-9:
            return None
        rows = list(self.rows)
        index = bisect_right([row[0] for row in rows], stamp)
        if index == len(rows):
            previous, pose, linear, angular = rows[-1]
            dt = stamp-previous
            if dt > self.extrapolation+1.e-9:
                return None
            out = pose.copy()
            out[:3, 3] += pose[:3, :3] @ linear * dt
            out[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(angular*dt).as_matrix()
            return out
        a, b = rows[max(0, index-1)], rows[index]
        fraction = (stamp-a[0])/(b[0]-a[0])
        rotations = Rotation.from_matrix(np.stack([a[1][:3, :3], b[1][:3, :3]]))
        out = np.eye(4)
        out[:3, :3] = Slerp([a[0], b[0]], rotations)([stamp]).as_matrix()[0]
        out[:3, 3] = a[1][:3, 3]+fraction*(b[1][:3, 3]-a[1][:3, 3])
        return out


def decode_xyz(message):
    """Decode XYZ respecting field offsets, endian, row padding and point step."""
    fields = {field.name: field for field in message.fields}
    if not all(name in fields for name in ('x', 'y', 'z')):
        raise ValueError('PointCloud2 lacks XYZ')
    width, height = int(message.width), int(message.height)
    point_step, row_step = int(message.point_step), int(message.row_step)
    if width < 0 or height < 0 or point_step <= 0 or row_step < width*point_step:
        raise ValueError('invalid PointCloud2 dimensions')
    if len(message.data) < row_step*height:
        raise ValueError('truncated PointCloud2 buffer')
    if not width or not height:
        return np.empty((0, 3))
    endian = '>' if message.is_bigendian else '<'
    values = []
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype not in (7, 8) or field.count != 1:
            raise ValueError('XYZ fields must be scalar float32 or float64')
        dtype = np.dtype(endian+('f4' if field.datatype == 7 else 'f8'))
        if field.offset < 0 or field.offset+dtype.itemsize > point_step:
            raise ValueError('invalid PointCloud2 field offset')
        value = np.ndarray((height, width), dtype=dtype, buffer=message.data,
                           offset=field.offset, strides=(row_step, point_step))
        values.append(value.reshape(-1).astype(float))
    return np.column_stack(values)
