"""Shared real/sim LiDAR geometry. Pure NumPy/SciPy; no ROS dependencies."""
from collections import deque
import xml.etree.ElementTree as ET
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
        if data.get('frame') not in ('base_footprint', profile.get('base_frame', 'base_footprint')):
            raise ValueError('body filter must use base_footprint or the configured base_frame coordinates')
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


def fixed_mount(path, base_frame, lidar_frame):
    """Compose a fixed URDF chain for real and simulated mounting alike."""
    edges = {}
    for joint in ET.parse(Path(path)).getroot().findall('joint'):
        if joint.get('type') != 'fixed':
            continue
        parent, child = joint.find('parent'), joint.find('child')
        if parent is None or child is None:
            continue
        origin = joint.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        edges.setdefault(parent.get('link'), []).append((child.get('link'), mounting_transform(xyz, rpy)))
    queue = deque([(base_frame, np.eye(4))]);seen = set()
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


def mid360_quality_mask(points, tags, near_range=.75):
    """MID360 tag groups: other/particles/dragging, 0=high, 1=medium, 2=low.

    Reject low-confidence returns everywhere. In the measured near-body zone,
    keep high-confidence returns only; do not remove a genuine nearby obstacle
    just because its range is short. Bits 6..7 are reserved, not quality flags.
    Protocol: Livox-SDK/livox_wiki_en, mid360/livox_eth_protocol_mid360.md §2.4.
    This is MID360-specific, not the different legacy Livox return-number tag.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    tags = np.asarray(tags, dtype=np.uint8).reshape(-1)
    if len(tags) != len(points) or not np.isfinite(near_range) or near_range < 0.:
        raise ValueError('invalid MID360 tags or near range')
    low = ((tags & 3) >= 2) | (((tags >> 2) & 3) >= 2) | (((tags >> 4) & 3) >= 2)
    near = np.sum(points*points, axis=1) <= near_range*near_range
    return ~low & (~near | ((tags & 0x3f) == 0))


def body_self_mask(body, boxes, margin=.02, yaw_swept=False):
    bounds = np.asarray(boxes,dtype=float).reshape(-1,6)
    if not np.isfinite(bounds).all() or np.any(bounds[:,3:]<=bounds[:,:3]):
        raise ValueError('invalid body bounds')
    if not np.isfinite(margin) or not 0 <= margin <= .20:
        raise ValueError('body margin must be within 0..0.20 m')
    mask=np.zeros(len(body),dtype=bool)
    for box in bounds:
        if yaw_swept:
            # Union of every chassis heading about the shared yaw axis. The
            # gimbal reference does not falsely claim to know chassis yaw.
            extent=np.maximum(np.abs(box[:2]),np.abs(box[3:5]))+margin
            mask |= ((np.sum(body[:,:2]**2,axis=1)<=np.sum(extent**2))
                     &(body[:,2]>=box[2]-margin)&(body[:,2]<=box[5]+margin))
        else:
            mask |= np.all((body>=box[:3]-margin)&(body<=box[3:]+margin),axis=1)
    return mask


def level_body_points(body, base_rotation, cloud_height):
    yaw=np.arctan2(base_rotation[1,0],base_rotation[0,0])
    yaw_rotation=Rotation.from_euler('z',yaw).as_matrix()
    return body@(yaw_rotation.T@base_rotation).T-np.array([0.,0.,cloud_height])


def process_scan(points, mount, base_rotation, boxes, margin=.02, cloud_height=.506, yaw_swept=False):
    """Apply mounting exactly once, remove chassis, then level roll/pitch."""
    points=np.asarray(points,dtype=float).reshape(-1,3)
    points=valid_sensor_returns(points)
    body=sensor_to_body(points,mount)
    self_mask=body_self_mask(body,boxes,margin,yaw_swept=yaw_swept)
    return level_body_points(body[~self_mask],base_rotation,cloud_height),int(self_mask.sum())
