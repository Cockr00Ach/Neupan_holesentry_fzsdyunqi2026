"""Shared real/sim LiDAR geometry. Pure NumPy/SciPy; no ROS dependencies."""
import numpy as np
from scipy.spatial.transform import Rotation


def mounting_transform(xyz, rpy):
    matrix = np.eye(4)
    values = np.asarray([*xyz,*rpy], dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError('mount xyz/rpy must contain six finite metres/radians')
    matrix[:3,:3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
    matrix[:3,3] = values[:3]
    return matrix


def sensor_to_body(points, mount):
    points = np.asarray(points,dtype=float).reshape(-1,3)
    return points@mount[:3,:3].T+mount[:3,3]


def body_self_mask(body, boxes, margin=.02):
    bounds = np.asarray(boxes,dtype=float).reshape(-1,6)
    if not np.isfinite(bounds).all() or np.any(bounds[:,3:]<=bounds[:,:3]):
        raise ValueError('invalid body bounds')
    if not np.isfinite(margin) or not 0 <= margin <= .10:
        raise ValueError('body margin must be within 0..0.10 m')
    mask=np.zeros(len(body),dtype=bool)
    for box in bounds:
        mask |= np.all((body>=box[:3]-margin)&(body<=box[3:]+margin),axis=1)
    return mask


def level_body_points(body, base_rotation, cloud_height):
    yaw=np.arctan2(base_rotation[1,0],base_rotation[0,0])
    yaw_rotation=Rotation.from_euler('z',yaw).as_matrix()
    return body@(yaw_rotation.T@base_rotation).T-np.array([0.,0.,cloud_height])


def process_scan(points, mount, base_rotation, boxes, margin=.02, cloud_height=.506):
    """Apply mounting exactly once, remove chassis, then level roll/pitch."""
    points=np.asarray(points,dtype=float).reshape(-1,3)
    points=points[np.isfinite(points).all(axis=1)]
    body=sensor_to_body(points,mount)
    self_mask=body_self_mask(body,boxes,margin)
    return level_body_points(body[~self_mask],base_rotation,cloud_height),int(self_mask.sum())
