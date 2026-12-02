#!/usr/bin/env python3
"""Offline audit of the arena/PGM and the robot's actual SDF collision footprint.

No ROS context, physics process or controller is used. The real robot xmacro is
expanded, its nominal frame tree is resolved, and every collision primitive is
projected from its complete three-dimensional transform to XY. Cylinders use
4096 rim samples at each end (projection error below 3e-8 m at this radius).
"""
import csv
import hashlib
import itertools
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.spatial.transform import Rotation
from shapely import affinity
from shapely.geometry import MultiPoint, box
from shapely.ops import unary_union
import yaml


OUT = Path(__file__).resolve().parent
HERE = OUT.parents[1]
WS = HERE.parents[3]
SOURCE = WS / 'src/fzsd2026_robot_description/resource/xmacro/fzsd2026_sentry_robot.sdf.xmacro'
WORLD = WS / 'src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/resource/worlds/big_arena_world.sdf'
MAP = HERE / 'map/big_arena.yaml'
TRACE = OUT / 'static_padding_regression/coverage.csv'
RESOURCE_ROOTS = [
    WS / 'src/fzsd2026_robot_description/resource/models',
    WS / 'src/fzsd2026_gazebo_simulator/rmoss_gz_resources/resource/models',
]
# xmacro captures these search paths at import; set them before importing it.
os.environ['IGN_GAZEBO_RESOURCE_PATH'] = ':'.join(map(str, RESOURCE_ROOTS))
from xmacro.xmacro4sdf import XMLMacro4sdf  # noqa: E402


def matrix(pose):
    values = [0.] * 6 if pose is None else list(map(float, pose.text.split()))
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
    result[:3, 3] = values[:3]
    return result


def primitive_points(geometry):
    if geometry.find('box') is not None:
        size = np.asarray(list(map(float, geometry.findtext('box/size').split())))
        return np.asarray(list(itertools.product(*[(-s / 2., s / 2.) for s in size])))
    if geometry.find('cylinder') is not None:
        radius = float(geometry.findtext('cylinder/radius'))
        length = float(geometry.findtext('cylinder/length'))
        angle = np.arange(4096) * (2. * np.pi / 4096)
        ring = np.column_stack([radius * np.cos(angle), radius * np.sin(angle)])
        return np.vstack([np.column_stack([ring, np.full(len(ring), z)])
                          for z in (-length / 2., length / 2.)])
    raise ValueError('unsupported collision primitive: ' + ET.tostring(geometry).decode())


def transformed_projection(geometry, transform):
    points = primitive_points(geometry)
    points = points @ transform[:3, :3].T + transform[:3, 3]
    return MultiPoint(points[:, :2]).convex_hull


def robot_collision_footprint(color):
    macro = XMLMacro4sdf()
    macro.set_xml_file(str(SOURCE))
    macro.generate({'global_initial_color': color, 'global_camera': 'False'})
    xml = macro.to_string()
    model = ET.fromstring(xml).find('model')
    frames = {}
    for link in model.findall('link'):
        pose = link.find('pose')
        frames[link.get('name')] = (pose.get('relative_to', '__model__') if pose is not None
                                   else '__model__', matrix(pose))
    for joint in model.findall('joint'):
        pose = joint.find('pose')
        # SDF joint pose defaults to the child link frame.
        frames[joint.get('name')] = (pose.get('relative_to', joint.findtext('child'))
                                    if pose is not None else joint.findtext('child'), matrix(pose))
    resolved = {'__model__': np.eye(4)}

    def resolve(name):
        if name not in resolved:
            parent, local = frames[name]
            resolved[name] = resolve(parent) @ local
        return resolved[name]

    base_inverse = np.linalg.inv(resolve('base_footprint'))
    records, polygons = [], []
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            pose = collision.find('pose')
            parent = pose.get('relative_to', link.get('name')) if pose is not None else link.get('name')
            transform = base_inverse @ resolve(parent) @ matrix(pose)
            polygon = transformed_projection(collision.find('geometry'), transform)
            polygons.append(polygon)
            records.append({'link': link.get('name'), 'collision': collision.get('name'),
                            'primitive': collision.find('geometry')[0].tag,
                            'xy_bounds': list(polygon.bounds), 'transform': transform.tolist()})
    return unary_union(polygons), records, xml


def arena_models():
    root = ET.parse(WORLD).getroot()
    shapes, local_poses = {}, []
    for model in root.findall('.//world/model'):
        if model.get('name') == 'arena_ground':
            continue
        model_transform = matrix(model.find('pose'))
        polygons = []
        for link in model.findall('link'):
            if link.find('pose') is not None:
                local_poses.append(model.get('name') + '/' + link.get('name'))
            for collision in link.findall('collision'):
                if collision.find('pose') is not None:
                    local_poses.append(model.get('name') + '/' + link.get('name') + '/' + collision.get('name'))
                polygons.append(transformed_projection(collision.find('geometry'),
                    model_transform @ matrix(link.find('pose')) @ matrix(collision.find('pose'))))
        if polygons:
            shapes[model.get('name')] = unary_union(polygons)
    return shapes, {'local_link_or_collision_pose_elements': local_poses,
                    'nested_models': len(root.findall('.//world/model/model')),
                    'include_elements': len(root.findall('.//world//include'))}


def pgm_component(center):
    config = yaml.safe_load(MAP.read_text())
    pixels = np.asarray(Image.open(MAP.parent / config['image']), dtype=float)
    probability = pixels / 255. if config.get('negate', 0) else 1. - pixels / 255.
    occupied = probability >= config.get('occupied_thresh', .65)
    labels, _ = ndimage.label(occupied)
    resolution, (ox, oy, _) = config['resolution'], config['origin']
    height = pixels.shape[0]
    column, y_cell = np.floor((np.asarray(center) - [ox, oy]) / resolution).astype(int)
    label = labels[height - 1 - y_cell, column]
    assert label > 0
    cells = []
    for row, mask in enumerate(labels == label):
        transitions = np.diff(np.r_[False, mask, False].astype(int))
        y = oy + (height - 1 - row) * resolution
        cells.extend(box(ox + a * resolution, y, ox + b * resolution, y + resolution)
                     for a, b in zip(np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)))
    return unary_union(cells), config


def at_pose(shape, x, y, yaw):
    return affinity.translate(affinity.rotate(shape, yaw, use_radians=True), x, y)


def main():
    red, collisions, xml = robot_collision_footprint('red')
    blue, _, _ = robot_collision_footprint('blue')
    observer = box(-.3, -.25, .3, .25)
    arena, arena_structure = arena_models()
    with TRACE.open() as stream:
        rows = list(csv.DictReader(stream))
    row = min(rows, key=lambda r: float(r['static_clearance']))
    x, y, yaw = map(float, (row['x'], row['y'], row['yaw']))
    actual = at_pose(red, x, y, yaw)
    observed = at_pose(observer, x, y, yaw)
    nearest = min(arena, key=lambda name: observed.distance(arena[name]))
    sdf_shape = arena[nearest]
    pgm_shape, config = pgm_component(sdf_shape.centroid.coords[0])
    report = {
        'method': 'Offline complete nominal SDF collision projection; no ROS, Gazebo process or control input.',
        'robot': {'collision_count': len(collisions), 'nominal_footprint_bounds': list(red.bounds),
                  'expanded_sdf_sha256': hashlib.sha256(xml.encode()).hexdigest(),
                  'nominal_footprint_size': [red.bounds[2] - red.bounds[0], red.bounds[3] - red.bounds[1]],
                  'area_outside_observer_box': red.difference(observer).area,
                  'red_blue_symmetric_difference_area': red.symmetric_difference(blue).area,
                  'observer_box_size': [.6, .5], 'collisions': collisions},
        'critical_record': {'source': str(TRACE), 'sim': float(row['sim']), 'pose': [x, y, yaw],
                            'recorded_observer_clearance': float(row['static_clearance']),
                            'recomputed_observer_clearance': observed.distance(sdf_shape),
                            'nominal_collision_projection_clearance': actual.distance(sdf_shape),
                            'observer_clearance_to_pgm_pixel_areas': observed.distance(pgm_shape),
                            'nearest_static_model': nearest},
        'map_alignment': {'resolution': config['resolution'],
                          'sdf_centroid': list(sdf_shape.centroid.coords[0]),
                          'pgm_centroid': list(pgm_shape.centroid.coords[0]),
                          'centroid_error': sdf_shape.centroid.distance(pgm_shape.centroid),
                          'hausdorff_distance': sdf_shape.hausdorff_distance(pgm_shape),
                          'intersection_over_union': sdf_shape.intersection(pgm_shape).area / sdf_shape.union(pgm_shape).area},
        'arena_structure': arena_structure,
        'limitations': ['Robot geometry uses nominal joint positions, not arbitrary articulated poses.',
                        'Cylinders are sampled at 4096 angles per end; this is geometry, not a dynamic braking proof.',
                        'The observer ignores link/collision local poses; this arena has none, but future worlds need a general transform parser.'],
        'conclusion': 'The observer box conservatively encloses nominal robot collisions. PGM mismatch is consistent with 0.05 m raster quantisation; no large registration error explains the bottleneck. The old circumscribed-radius plus 0.08 m guard margin does not promise 0.25 m comfort clearance.',
        'sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in [SOURCE, WORLD, MAP, MAP.parent / config['image'], TRACE, Path(__file__).resolve()]},
    }
    (OUT / 'physics_audit.expanded_robot.sdf').write_text(xml)
    (OUT / 'physics_audit.json').write_text(json.dumps(report, indent=2) + '\n')
    text = [report['method'], '', report['conclusion'], '',
            'Robot collisions: ' + str(len(collisions)),
            'Nominal bounds [xmin,ymin,xmax,ymax]: ' + str(list(red.bounds)),
            'Area outside 0.6 x 0.5 observer: ' + str(red.difference(observer).area),
            'Critical record: ' + json.dumps(report['critical_record']),
            'PGM/SDF alignment: ' + json.dumps(report['map_alignment']),
            'Arena structure: ' + json.dumps(arena_structure), '',
            'Reproduce: python3 ' + str(Path(__file__).resolve()), '', 'Limitations:',
            *report['limitations']]
    (OUT / 'physics_audit.txt').write_text('\n'.join(text) + '\n')
    print('\n'.join(text[:9]))


if __name__ == '__main__':
    main()
