"""Articulated mount math. Feedback is explicit; no MCU zero/yaw is invented.

T_A_B maps coordinates in B into A. IMU twists are expressed in the IMU frame.
This module does not subscribe, command hardware, or change the active profile.
"""
from collections import deque
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import inverse, transform, vector


def rigid(value):
    value = np.asarray(value, dtype=float).reshape(4, 4)
    rotation = value[:3, :3]
    if (not np.isfinite(value).all() or not np.allclose(value[3], [0, 0, 0, 1])
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1., atol=1e-6)):
        raise ValueError('invalid rigid transform')
    return value


def mount_chain(path, parent_frame, child_frame, positions=None):
    """Read fixed/revolute URDF transforms; missing joint feedback is an error."""
    edges = {}
    for joint in ET.parse(path).getroot().findall('joint'):
        edges.setdefault(joint.find('parent').get('link'), []).append(joint)
    parents = {joint.find('child').get('link'): parent
               for parent, joints in edges.items() for joint in joints}
    ancestors, cursor = set(), child_frame
    while cursor != parent_frame:
        if cursor in ancestors or cursor not in parents:
            raise ValueError('no unambiguous mounting chain')
        ancestors.add(cursor)
        cursor = parents[cursor]
    queue = deque([(parent_frame, np.eye(4), frozenset())])
    positions = positions or {}
    while queue:
        frame, accumulated, visited = queue.popleft()
        if frame == child_frame:
            return accumulated
        if frame in visited:
            raise ValueError('cycle in mounting chain')
        for joint in edges.get(frame, []):
            if joint.find('child').get('link') not in ancestors:
                continue
            origin = joint.find('origin')
            xyz = vector((origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split(), 3)
            rpy = vector((origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split(), 3)
            value = transform(xyz, Rotation.from_euler('xyz', rpy).as_quat())
            kind, name = joint.get('type'), joint.get('name')
            if kind in ('continuous', 'revolute'):
                if name not in positions:
                    raise ValueError('missing measured joint position: '+name)
                angle = float(positions[name])
                if not math.isfinite(angle):
                    raise ValueError('nonfinite joint position')
                axis = joint.find('axis')
                axis = vector((axis.get('xyz', '1 0 0') if axis is not None else '1 0 0').split(), 3)
                norm = np.linalg.norm(axis)
                if norm < 1e-9:
                    raise ValueError('zero joint axis')
                value = value @ transform(orientation=Rotation.from_rotvec(axis/norm*angle).as_quat())
            elif kind != 'fixed':
                raise ValueError('unsupported mounting joint: '+str(kind))
            queue.append((joint.find('child').get('link'), accumulated @ value, visited | {frame}))
    raise ValueError(f'no mounting chain from {parent_frame} to {child_frame}')


def articulated_poses(world_imu, gimbal_lidar, imu_lidar, chassis_gimbal):
    """Return actual gimbal/chassis poses, retaining the moving sensor lever arm."""
    gimbal_imu = rigid(gimbal_lidar) @ inverse(rigid(imu_lidar))
    world_gimbal = rigid(world_imu) @ inverse(gimbal_imu)
    world_chassis = world_gimbal @ inverse(rigid(chassis_gimbal))
    return world_gimbal, world_chassis


def chassis_twist(linear_imu, angular_imu, chassis_gimbal, gimbal_imu,
                  joint_axis_chassis, joint_rate):
    """Remove joint rotation AND its translating lever arm from IMU motion.

    joint_axis_chassis is a unit joint axis expressed in chassis coordinates;
    joint_rate is measured in rad/s. This handles one yaw joint, not pitch too.
    """
    axis = vector(joint_axis_chassis, 3)
    if not np.isclose(np.linalg.norm(axis), 1., atol=1e-6) or not math.isfinite(joint_rate):
        raise ValueError('joint axis must be unit length and rate finite')
    chassis_gimbal, gimbal_imu = rigid(chassis_gimbal), rigid(gimbal_imu)
    chassis_imu = chassis_gimbal @ gimbal_imu
    relative_omega = axis * joint_rate
    omega = chassis_imu[:3, :3] @ vector(angular_imu, 3) - relative_omega
    arm_from_pivot = chassis_gimbal[:3, :3] @ gimbal_imu[:3, 3]
    relative_velocity = np.cross(relative_omega, arm_from_pivot)
    velocity = (chassis_imu[:3, :3] @ vector(linear_imu, 3)
                - np.cross(omega, chassis_imu[:3, 3]) - relative_velocity)
    return velocity, omega


def reference_velocity(world_velocity, world_reference):
    """Convert world velocity once into a level reference's XY heading axes."""
    rotation = rigid(world_reference)[:3, :3]
    heading = math.atan2(rotation[1, 0], rotation[0, 0])
    c, s = math.cos(heading), math.sin(heading)
    x, y = vector(world_velocity, 2)
    return np.array([c*x+s*y, -s*x+c*y])
