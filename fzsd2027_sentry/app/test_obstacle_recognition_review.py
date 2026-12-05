"""Measured 3-D counterexamples: sparse hazards, floor ordering and ceilings."""
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from mapping_evidence import endpoint_evidence
from real_cloud import ground_relative
from web.map_builder import GridMapper
from neupan_ros2_bridge import NeuPANBridge


@pytest.mark.parametrize('count', [1, 2, 3, 4])
def test_few_real_pole_returns_reach_realtime_obstacles_and_local_grid(count):
    # A distant thin pole can yield few returns even in an otherwise dense
    # scan. Exercise the actual production callback, not a copied classifier.
    floor = np.array([[1.+i*.1, -.5, -.506] for i in range(20)])
    pole = np.array([[1.2, .1, .14+i*.04-.506] for i in range(count)])
    sensor_points = np.vstack([floor, pole])
    params = dict(expected_points_frame='neupan_sensor', raw_mounted_points=False,
                  points_body_filtered=True, fit_local_ground=False)
    grid_update = Mock()
    node = NS(
        robot_state=np.zeros((3, 1)),
        get_parameter=lambda name: NS(value=params[name]),
        _read_points=lambda _: sensor_points.T.copy(),
        _scan_pose_history=deque([(1., 0., 0., 0., 0., 0., 0.)]),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=1_010_000_000)),
        _cloud_count=0, _cloud_stamp=None, lidar_height=.506,
        ground_clearance=.10, max_range=12., mapping_observations_pub=None,
        box_length=.6, box_width=.5, box_height=.5, self_margin=.02,
        max_points=900, obstacle_points=None, _update_local_grid=grid_update,
    )
    message = NS(header=NS(frame_id='neupan_sensor', stamp=NS(sec=1, nanosec=0)))
    NeuPANBridge.pointcloud_callback(node, message)
    assert node.obstacle_points is not None, 'thin real obstacle was discarded by total point count'
    assert node.obstacle_points.shape == (3, count)
    np.testing.assert_allclose(node.obstacle_points[:2].T, pole[:, :2])
    np.testing.assert_allclose(node.obstacle_points[2], pole[:, 2]+.506)
    grid_update.assert_called_once()


def test_new_obstacle_immediately_withdraws_previously_free_map_cell():
    mapper = GridMapper(.05, (4., 4.), (0., 0.), obstacle_confirmations=3)
    point = np.array([[1., .2, .18]])
    gx, gy = mapper.world_to_cell(point[0, :2])
    for _ in range(12):
        mapper.update_observations(None, point)
    assert mapper.free()[gy, gx]
    for _ in range(3):
        mapper.update_observations(point, None)
        assert not mapper.free()[gy, gx], 'new measured hazard still published as free'
    # Negative old evidence can delay confirmation, but must not keep it free.
    for _ in range(5):
        mapper.update_observations(point, None)
    assert mapper.occupied()[gy, gx]


def test_floor_selection_is_order_independent_and_retains_twelve_cm_curb():
    # A real floor plus secondary 3.5cm returns occupies the same XY bins.
    # Packet ordering must not pick the upper echo as a raised ground plane.
    x, y = np.meshgrid(np.linspace(.5, 3., 30), np.linspace(-2., 2., 30))
    xy = np.column_stack([x.ravel(), y.ravel()])
    floor = np.column_stack([xy, np.zeros(len(xy))])
    upper = floor.copy(); upper[:, 2] = .035
    curb = np.array([[2., .6, .12]])
    results = []
    for points in (np.vstack([upper, floor, curb]), np.vstack([floor, upper, curb])):
        corrected, plane = ground_relative(points)
        evidence = endpoint_evidence(corrected, footprint_radius=0.)
        curb_rows = evidence[np.linalg.norm(evidence[:, :2]-curb[0, :2], axis=1)<1e-5]
        assert len(curb_rows) == 1 and curb_rows[0, 3] == 1., '12cm curb became free floor'
        assert corrected[-1, 2] >= .10
        results.append(plane)
    np.testing.assert_allclose(results[0], results[1], atol=1e-10)


def test_observed_floor_under_clear_ceiling_remains_observed_free():
    evidence = endpoint_evidence([[2., 0., 0.], [2., 0., 2.5]],
                                 max_height=.70, footprint_radius=0.)
    np.testing.assert_allclose(evidence, [[2., 0., 0., 0.]])


def test_ceiling_without_floor_does_not_invent_ground_or_free_rays():
    evidence = endpoint_evidence([[2., 0., 2.5], [3., 0., 2.5]], footprint_radius=0.)
    assert evidence.shape == (0, 4)


def test_sparse_floor_or_no_floor_never_fits_raised_platform_as_ground():
    platform = np.array([[1.+i*.1, .5, .12] for i in range(10)])
    corrected, plane = ground_relative(platform)
    np.testing.assert_array_equal(plane, np.zeros(3))
    np.testing.assert_array_equal(corrected, platform)
    evidence = endpoint_evidence(corrected, footprint_radius=0.)
    assert len(evidence) == len(platform)
    assert np.all(evidence[:, 3] == 1.)


def test_real_low_hanging_obstacle_still_overrides_ground_in_same_column():
    evidence = endpoint_evidence([[2., 0., 0.], [2., 0., .55]],
                                 max_height=.70, footprint_radius=0.)
    np.testing.assert_allclose(evidence, [[2., 0., .55, 1.]])


def test_sparse_negative_noise_does_not_tilt_floor_or_erase_low_curb():
    x, y = np.meshgrid(np.linspace(.5, 3., 30), np.linspace(-2., 2., 30))
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    noise = floor[[2, 85, 214, 405, 704]].copy(); noise[:, 2] = -.11
    curb = np.array([[1.5, .3, .12]])
    for points in (np.vstack([noise, floor, curb]), np.vstack([floor, noise, curb])):
        corrected, plane = ground_relative(points)
        np.testing.assert_allclose(plane, 0., atol=1e-10)
        assert corrected[-1, 2] >= .119


def test_wall_foot_and_low_body_collision_returns_take_priority_over_floor():
    evidence = endpoint_evidence([[2., 0., 0.], [2., 0., .15],
                                  [2., 0., .4], [2., 0., .65]], footprint_radius=0.)
    assert len(evidence) == 1 and evidence[0, 3] == 1.
    assert evidence[0, 2] >= .1


def _run_scene_through_callback_and_local_grid(ground_points, max_points=900, clearance=.04):
    sensor_points = np.asarray(ground_points, dtype=float).copy()
    sensor_points[:, 2] -= .506
    params = dict(expected_points_frame='neupan_sensor', raw_mounted_points=False,
                  points_body_filtered=True, fit_local_ground=False,
                  local_grid_size=[12., 12.], local_grid_resolution=.05,
                  local_grid_decay=6.)
    node = NS(
        robot_state=np.zeros((3, 1)),
        get_parameter=lambda name: NS(value=params[name]),
        _read_points=lambda _: sensor_points.T.copy(),
        _scan_pose_history=deque([(1., 0., 0., 0., 0., 0., 0.)]),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=1_010_000_000)),
        _cloud_count=0, _cloud_stamp=None, lidar_height=.506,
        ground_clearance=clearance, max_range=12., mapping_observations_pub=None,
        box_length=.6, box_width=.5, box_height=.5, self_margin=.02,
        max_points=max_points, obstacle_points=None,
        use_local_grid=True, local_grid=None, get_logger=Mock(return_value=Mock()),
    )
    node._update_local_grid = lambda cloud: NeuPANBridge._update_local_grid(node, cloud)
    message = NS(header=NS(frame_id='neupan_sensor', stamp=NS(sec=1, nanosec=0)))
    NeuPANBridge.pointcloud_callback(node, message)
    return node


def _grid_contains(grid, xy):
    gx, gy = grid.world_to_grid(xy)
    return grid.occupied().reshape(grid.height, grid.width)[gy, gx]


def test_many_ceiling_returns_do_not_hide_single_five_cm_obstacle():
    ceiling = np.column_stack([np.linspace(.7, 5., 1800),
                               np.full(1800, 1.), np.full(1800, 2.5)])
    pole = np.array([[1.1, 0., .05]])
    node = _run_scene_through_callback_and_local_grid(np.vstack([ceiling, pole]))
    np.testing.assert_allclose(node.obstacle_points, pole.T)
    assert node.local_grid.min_height == pytest.approx(.04)
    assert _grid_contains(node.local_grid, pole[0, :2])
    # High 3-D beams may not make a fake obstacle column in the stop guard.
    assert not _grid_contains(node.local_grid, ceiling[900, :2])


def test_sparse_low_pole_enters_full_guard_before_bounded_neural_input():
    wall = np.column_stack([np.full(1800, 4.), np.linspace(-3., 3., 1800),
                            np.full(1800, .30)])
    pole = np.array([[1.1, 0., .05]])
    # A naive regular stride omits index one; coverage must not depend on it.
    points = np.vstack([wall[:1], pole, wall[1:]])
    node = _run_scene_through_callback_and_local_grid(points, max_points=32)
    assert node.obstacle_points.shape[1] <= 32
    assert _grid_contains(node.local_grid, pole[0, :2])
    assert _grid_contains(node.local_grid, wall[400, :2])


def test_floor_tolerance_ambiguity_and_low_collision_height_are_separate():
    points = np.array([[1., 0., .0249], [2., 0., .025], [3., 0., .03],
                       [4., 0., .05], [5., 0., .09]])
    evidence = endpoint_evidence(points, ground_clearance=.04,
        ground_tolerance=.025, footprint_radius=0.)
    by_x = {int(row[0]): row[3] for row in evidence}
    assert by_x[1] == 0.
    assert 3 not in by_x, 'ambiguous 3cm return must not invent free floor'
    assert by_x[4] == 1. and by_x[5] == 1.
    assert 2 not in by_x, 'exact 2.5cm boundary is conservatively unknown'


def test_dense_noisy_floor_does_not_raise_false_walls_or_hide_five_cm_curb():
    rng = np.random.default_rng(20261204)
    x, y = np.meshgrid(np.linspace(-4., 4., 30), np.linspace(-4., 4., 30))
    xy = np.repeat(np.column_stack([x.ravel(), y.ravel()]), 20, axis=0)
    floor = np.column_stack([xy, rng.normal(0., .01, len(xy))])
    curb = np.column_stack([np.full(100, 2.5), np.linspace(-.8, .8, 100),
                            .05+rng.normal(0., .002, 100)])
    cloud = np.vstack([floor, curb])
    curb_mask = np.r_[np.zeros(len(floor), dtype=bool), np.ones(len(curb), dtype=bool)]
    planes = []
    for order in (np.arange(len(cloud)), rng.permutation(len(cloud))):
        corrected, plane = ground_relative(cloud[order])
        floor_false_obstacles = np.mean(corrected[~curb_mask[order], 2] >= .04)
        curb_retained = np.mean(corrected[curb_mask[order], 2] >= .04)
        assert floor_false_obstacles < .005, (
            '1cm Gaussian floor noise became excessive 4cm collision evidence',
            floor_false_obstacles, plane.tolist())
        assert curb_retained >= .98, ('real 5cm curb lost during floor normalization', curb_retained)
        assert abs(plane[2]) < .01
        planes.append(plane)
    np.testing.assert_allclose(planes[0], planes[1], atol=1e-10)
