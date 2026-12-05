"""Shared real/sim LiDAR geometry. Pure NumPy/SciPy; no ROS dependencies."""
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
import yaml


def resolve_body_filter(profile=None, directory=None):
    """Resolve one body geometry for real input, native LIO and simulation.

    Explicit old-style boxes remain available for a calibrated custom vehicle.
    The default is a union of source-derived parts, not a solid cuboid over air.
    """
    profile = profile or {}
    if 'self_filter_boxes' in profile:
        boxes = profile['self_filter_boxes']
        margin = float(profile.get('self_filter_margin', .02))
    else:
        name = profile.get('body_filter')
        path = (Path(name).expanduser() if name else
                Path(__file__).resolve().parent/'config/robot_body.yaml')
        if not path.is_absolute(): path = Path(directory or '.')/path
        data = yaml.safe_load(path.read_text())
        if data.get('frame') != 'base_footprint':
            raise ValueError('body filter must use base_footprint coordinates')
        boxes = [value for part in data['parts'] for value in part['bounds']]
        margin = float(profile.get('self_filter_margin', data.get('margin', .02)))
    if not len(boxes): raise ValueError('body filter must contain geometry')
    body_self_mask(np.empty((0,3)),boxes,margin)
    return [float(value) for value in boxes],margin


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


def valid_sensor_returns(points, min_range=.10):
    """Reject invalid returns and the sensor housing's unobservable near field."""
    if not np.isfinite(min_range) or not 0 <= min_range <= .5:
        raise ValueError('LiDAR minimum raw range must be between 0 and .5 m')
    points=np.asarray(points,dtype=float).reshape(-1,3)
    keep=np.isfinite(points).all(axis=1)&(np.linalg.norm(points,axis=1)>=min_range)
    return points[keep]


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
    points=valid_sensor_returns(points)
    body=sensor_to_body(points,mount)
    self_mask=body_self_mask(body,boxes,margin)
    return level_body_points(body[~self_mask],base_rotation,cloud_height),int(self_mask.sum())
