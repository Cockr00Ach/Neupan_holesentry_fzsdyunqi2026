"""Sparse packet, moving-reference and low-hazard terrain regressions."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from builtin_interfaces.msg import Time

from real_cloud import TerrainGroundFilter, ground_relative
from neupan_ros2_bridge import NeuPANBridge


@pytest.mark.parametrize('additional_slope', [0., .03])
def test_real_sparse_packets_no_longer_lose_floor_fit(additional_slope):
    root = Path(__file__).resolve().parents[1]
    with np.load(root/'verification/2026-12-08/terrain_ground/sparse_packets.npz') as capture:
        points, offsets, stamps, reference = (capture[k] for k in
            ('points', 'offsets', 'stamps', 'reference_floor'))
    ground = TerrainGroundFilter()
    old_invalid = new_invalid = old_false = new_false = 0
    for i, stamp in enumerate(stamps):
        scan = points[offsets[i]:offsets[i+1]].copy()
        # Fixed floor band measured across the whole static capture, independent
        # of each tested frame's fitted result. Inspect every recorded packet.
        r = np.linalg.norm(scan[:, :2], axis=1)
        floor = ((r > .5) & (r < 5.) & (scan[:, 1] > .3)
                 & (np.abs(scan[:, 2]-scan[:, :2]@reference[:2]-reference[2]) < .015))
        # Also reproduce a 3% residual tilt: the missing fits then turn those
        # same independently selected floor returns into persistent map hits.
        scan[:, 2] += additional_slope*scan[:, 1]
        old, _, before = ground_relative(scan, diagnostics=True)
        new, _, after = ground.process(scan, stamp, (0., 0., 0.))
        old_invalid += not before['valid']
        new_invalid += not after['valid']
        old_false += np.count_nonzero(old[floor, 2] >= .04)
        new_false += np.count_nonzero(new[floor, 2] >= .04)
    assert old_invalid >= 3, 'fixture must reproduce single-packet fitting failure'
    assert new_invalid == 0
    if additional_slope:
        assert old_false > 0 and new_false < old_false*.1
    else:
        assert old_false == new_false == 0


def test_sparse_floor_is_aligned_through_translation_yaw_vertical_motion_and_cached_models():
    ground = TerrainGroundFilter()
    rng = np.random.default_rng(31)
    x, y = np.meshgrid(np.linspace(.6, 3., 20), np.linspace(-1.5, 1.5, 20))
    xy = np.column_stack([x.ravel(), y.ravel()])
    floor = np.column_stack([xy, .02*xy[:, 0]-.01*xy[:, 1]])
    order = rng.permutation(len(floor))
    valid = 0
    for i in range(40):
        stamp = 1.+i*.02
        yaw, origin, base_z = i*.015, np.array([i*.004, i*.002]), i*.0005
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        packet = floor[order[(np.arange(12)+12*i) % len(order)]].copy()
        pole = np.array([[1.3, .3, .02*1.3-.01*.3+.05]])
        scan = np.vstack([packet, pole])
        scan[:, :2] = (scan[:, :2]-origin)@rotation
        scan[:, 2] -= base_z
        result, _, status = ground.process(scan, stamp, (*origin, yaw), base_z)
        if status['valid']:
            valid += 1
            np.testing.assert_allclose(result[:-1, 2], 0., atol=.012)
            assert result[-1, 2] >= .04, 'single current low hazard was absorbed by buffered terrain'
    assert valid >= 25


def test_platform_without_ground_stays_obstacle_and_time_reset_expires_the_model():
    x, y = np.meshgrid(np.linspace(.6, 3., 25), np.linspace(-2., 2., 25))
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    ground = TerrainGroundFilter()
    assert ground.process(floor, 10., (0., 0., 0.))[2]['valid']
    platform = floor.copy(); platform[:, 2] = .12
    result, _, status = ground.process(platform, 1., (0., 0., 0.))
    assert not status['valid']
    np.testing.assert_allclose(result[:, 2], .12)
    ceiling = platform.copy(); ceiling[:, 2] = 2.5
    result, _, status = ground.process(ceiling, 2., (0., 0., 0.))
    assert not status['valid'] and status['support_points'] == 0
    np.testing.assert_allclose(result[:, 2], 2.5)


def test_unfitted_terrain_is_not_written_to_map_but_current_hazards_reach_guard():
    points = np.array([[1., 0., .12-.506], [2., 0., .3-.506]])
    params = dict(expected_points_frame='neupan_sensor', raw_mounted_points=False,
                  points_body_filtered=True, fit_local_ground=True)
    map_pub, guard = Mock(), Mock()
    node = NS(robot_state=np.zeros((3, 1)),
        get_parameter=lambda name: NS(value=params[name]), _read_points=lambda _: points.T,
        _scan_pose_history=deque([(1., 0., 0., 0., 0., 0., 0.)]),
        _scan_pose3d_history=deque([(1., 0., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.)]),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=1_010_000_000)),
        terrain_ground=TerrainGroundFilter(), _cloud_count=0, lidar_height=.506,
        ground_clearance=.04, max_range=12., mapping_observations_pub=map_pub,
        box_length=.6, box_width=.5, box_height=.5, self_margin=.02,
        max_points=900, obstacle_points=None, _update_local_grid=guard)
    message = NS(header=NS(frame_id='neupan_sensor', stamp=Time(sec=1)))
    NeuPANBridge.pointcloud_callback(node, message)
    assert not node._ground_filter_status['valid']
    map_pub.publish.assert_not_called()
    guard.assert_called_once()
    np.testing.assert_allclose(node.obstacle_points[2], [.12, .30])


def test_selected_real_profile_ten_cm_threshold_applies_to_guard_and_map_together():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root/'config/robot.yaml').read_text())['/**']['ros__parameters']
    assert config['ground_filter_mode'] == 'terrain' and config['ground_clearance'] == .10
    x, y = np.meshgrid(np.linspace(.6, 3., 20), np.linspace(-2., 2., 20))
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    hazards = np.array([[1., .2, .05], [1.5, .2, .09], [2., .2, .12], [2.5, .2, .18]])
    points = np.vstack([floor, hazards]); points[:, 2] -= .506
    params = dict(config, expected_points_frame='neupan_sensor', raw_mounted_points=False,
                  points_body_filtered=True, fit_local_ground=True)
    map_pub, guard = Mock(), Mock()
    node = NS(robot_state=np.zeros((3, 1)), map_frame='map',
        get_parameter=lambda name: NS(value=params[name]), _read_points=lambda _: points.T,
        _scan_pose_history=deque([(1., 0., 0., 0., 0., 0., 0.)]),
        _scan_pose3d_history=deque([(1., 0., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.)]),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=1_010_000_000)),
        terrain_ground=TerrainGroundFilter(), _cloud_count=0, lidar_height=.506,
        ground_clearance=config['ground_clearance'], max_range=12., mapping_observations_pub=map_pub,
        box_length=.6, box_width=.5, box_height=.5, self_margin=.02,
        max_points=900, obstacle_points=None, _update_local_grid=guard)
    message = NS(header=NS(frame_id='neupan_sensor', stamp=Time(sec=1)))
    NeuPANBridge.pointcloud_callback(node, message)
    assert node._ground_filter_status['valid']
    np.testing.assert_allclose(node.obstacle_points.T, hazards[2:], atol=1e-6)
    guard.assert_called_once()
    observation = map_pub.publish.call_args.args[0]
    evidence = np.frombuffer(observation.data, dtype='<f4').reshape(-1, 4)
    np.testing.assert_allclose(evidence[evidence[:, 3] == 1., :3], hazards[2:], atol=1e-6)
    # Ignored near-ground returns do not automatically establish free floor.
    assert not any(np.allclose(row[:2], hazards[0, :2]) for row in evidence)
