"""Reference-body regressions, independently derived from old description geometry.

Ground truth is the old SDF collision/kinematic model, rather than the current
filter box. This catches a broad crop deleting external obstacles in air above
or beside the body. It does not claim unknown real mounting offsets are known.
"""
from itertools import product
from pathlib import Path
import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from lidar_geometry import body_self_mask, mounting_transform, resolve_body_filter
from fzsd_sentry_hardware.geometry import remove_self_returns

def default_boxes():
    return resolve_body_filter()[0]


def test_field_margin_and_simulation_override_remain_distinct():
    directory = Path(__file__).resolve().parents[1] / 'config'
    real = yaml.safe_load((directory / 'mid360.yaml').read_text())
    simulation = yaml.safe_load((directory / 'sim_lidar.yaml').read_text())
    real_boxes, real_margin = resolve_body_filter(real, directory)
    sim_boxes, sim_margin = resolve_body_filter(simulation, directory)
    assert real_boxes == [-.30, -.30, -.02, .30, .30, .554]
    assert real_margin == 0.
    assert not real['self_filter_yaw_swept'] and real['self_filter_rotation_covered']
    assert sim_boxes == default_boxes()
    legacy = yaml.safe_load((directory / "mid360_legacy.yaml").read_text())
    assert resolve_body_filter(legacy,directory)[1] == .20
    assert sim_margin == .02


def test_field_margin_accepts_boundary_and_rejects_excess():
    boxes = [0., 0., 0., 1., 1., 1.]
    point = np.asarray([[-.15, .5, .5]])
    assert body_self_mask(point, boxes, .20).item()
    assert not body_self_mask(point, boxes, .02).item()
    for invalid in (.201, float('nan'), -.01):
        with pytest.raises(ValueError):
            body_self_mask(point, boxes, invalid)


def box_corners(center, size):
    return np.asarray(list(product(*[(-v/2, v/2) for v in size])))+np.asarray(center)


def reference_collision_points():
    """Old rmua19 model in base_footprint, including real joint limits."""
    points = [
        box_corners((0., 0., .121), (.36, .24, .13)),
        box_corners((-.122, 0., .253), (.1, .18, .146)),
        box_corners((.208, 0., .076), (.055, .367, .055)),
        box_corners((-.208, 0., .076), (.055, .367, .055)),
        box_corners((-.207, 0., .236), (.05, .28, .04)),
    ]
    # Wheels: radius .0758, width .0452, axis y, centres z=.076.
    angles = np.linspace(0., 2*np.pi, 73)
    for x, y in product((-.207, .207), (-.194, .194)):
        for side in (-.0452/2, .0452/2):
            points.append(np.column_stack([
                x+.0758*np.cos(angles), np.full(len(angles), y+side),
                .076+.0758*np.sin(angles)]))
    # Four armor plates, target plates and supports. Position and pitch come
    # from small_armor_with_support, not a hand-drawn car footprint.
    for xyz, azimuth in [((.197,0.,.137),0.),((0.,.116,.137),1.5708),
                         ((-.197,0.,.137),3.14),((0.,-.116,.137),-1.5708)]:
        rz = Rotation.from_euler('z', azimuth).as_matrix()
        support = box_corners((.015,0.,0.),(.03,.11,.08))
        points.append(support@rz.T+xyz)
        ry = Rotation.from_euler('y',-.262).as_matrix()
        for cx, size in [(0.,(.013,.135,.125)),(.012,(.008,.135,.125))]:
            plate = box_corners((cx,0.,.0625),size)@ry.T+(.075,0.,-.071)
            points.append(plate@rz.T+xyz)
    # Unbounded yaw and constrained pitch sweep. These collision dimensions
    # include the camera even though nav-only Gazebo disables that sensor.
    yaw_part = box_corners((0.,0.,.0885),(.065,.117,.177))
    pitch_parts = [
        box_corners((.015,0.,0.),(.1,.0915,.08)),
        box_corners((-.011,0.,.043),(.14801,.07,.065)),
        box_corners((.125,0.,0.),(.11,.043,.041)),
        box_corners((.125,0.,.045),(.08,.025,.033)),
    ]
    for yaw in np.linspace(-np.pi,np.pi,37):
        rz = Rotation.from_euler('z',yaw).as_matrix()
        points.append(yaw_part@rz.T+(0.,0.,.2136))
        for pitch in np.linspace(-.785,.5652,29):
            ry = Rotation.from_euler('y',pitch).as_matrix()
            for part in pitch_parts:
                points.append((part@ry.T+(0.,.004,.16))@rz.T+(0.,0.,.2136))
    return np.vstack(points)


def test_all_reference_collision_surfaces_are_filtered_with_offset_tilted_mount():
    body = reference_collision_points()
    mount = mounting_transform((.16,-.12,.256),(-np.pi/4,0.,np.pi/2))
    raw = (body-mount[:3,3])@mount[:3,:3]
    covered = body_self_mask(body,default_boxes(),.02)
    assert covered.all(), body[~covered][:10]
    # Unobservable returns within 10 cm of the sensor are rejected before the
    # body filter. Its counter counts only valid-range returns removed as body.
    valid_range = np.linalg.norm(raw,axis=1)>=.10
    assert np.any(~valid_range)  # Keep this fixture exercising the near field.
    filtered, count = remove_self_returns(raw,mount,default_boxes(),.02)
    assert count == np.count_nonzero(valid_range)
    assert filtered.shape == (0,3)


def test_nearby_upper_side_obstacles_are_not_erased_as_vehicle():
    # All are outside the reference moving upper assembly's swept radius .183m
    # plus .02m tolerance, above the low chassis/armor/wheels.
    obstacles = np.asarray([[.29,.24,.40],[-.29,-.24,.55],[.24,0.,.45],
                            [0.,-.24,.45],[.28,-.23,.59]])
    assert np.all(np.linalg.norm(obstacles[:,:2],axis=1)>.22)
    assert not body_self_mask(obstacles,default_boxes(),.02).any()


def test_real_extrinsic_mismatch_is_visible_and_not_solved_by_large_crop():
    body = np.asarray([[0.,.206,.13]])  # actual left armor surface
    actual = mounting_transform((.16,-.12,.256),(-np.pi/4,0.,np.pi/2))
    assumed = mounting_transform((.16,0.,.256),(-np.pi/4,0.,np.pi/2))
    raw = (body-actual[:3,3])@actual[:3,:3]
    correct, correct_count = remove_self_returns(raw,actual,default_boxes(),.02)
    wrong, wrong_count = remove_self_returns(raw,assumed,default_boxes(),.02)
    assert correct_count == 1 and len(correct)==0
    assert wrong_count == 0 and len(wrong)==1
