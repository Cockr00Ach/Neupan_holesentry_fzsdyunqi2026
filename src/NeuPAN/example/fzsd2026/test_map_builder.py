"""Offline map-fusion regressions; no ROS nodes or simulation are started."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from PIL import Image
import pytest
import yaml
from sensor_msgs.msg import PointCloud2, PointField

from web.map_builder import (GridMapper, L_FREE, L_OCC, MapBuilderNode,
                             decode_observations)


def value_at(mapper, xy):
    gx, gy = mapper.world_to_cell(np.asarray(xy, dtype=float))
    return mapper.logodds[gy, gx]


def test_twelve_metre_ray_marks_continuous_free_cells_once():
    mapper = GridMapper(.05, (28., 4.), (0., 0.))
    origin = np.array([.025, .025])
    hit = np.array([12.025, .025, .3])
    mapper.update([hit], origin)

    _, row = mapper.world_to_cell(origin)
    centers, _ = mapper.cell_to_world(np.arange(mapper.width), row)
    free = (centers > origin[0] + .25) & (centers < hit[0] - 1e-8)
    assert free.sum() > 230
    np.testing.assert_array_equal(mapper.logodds[row, free], L_FREE)
    assert value_at(mapper, hit[:2]) == pytest.approx(L_OCC)
    assert not mapper.known()[row, centers > hit[0] + .05].any()


@pytest.mark.parametrize('far_y', [.025, .04])
def test_nearest_low_return_occludes_far_high_return_in_same_bearing_bin(far_y):
    mapper = GridMapper(.05, (24., 4.), (0., 0.))
    origin = np.array([.025, .025])
    near, far = np.array([3.025, .025, .15]), np.array([9.025, far_y, 2.])
    mapper.update([near, far], origin)

    assert value_at(mapper, near[:2]) == pytest.approx(L_OCC)
    # The high return is itself observed, but does not prove the intervening
    # ground behind the low obstacle is traversable.
    assert value_at(mapper, far[:2]) == pytest.approx(L_OCC)
    behind = np.column_stack([np.arange(3.125, 8.925, .05),
                             np.full(len(np.arange(3.125, 8.925, .05)), .025)])
    gx, gy = mapper.world_to_cell(behind)
    np.testing.assert_array_equal(mapper.logodds[gy, gx], 0.)
    assert value_at(mapper, (2., .025)) == pytest.approx(L_FREE)


def test_vertical_rings_and_duplicate_returns_do_not_change_frame_weight():
    cloud = np.array([[3.025, .025, .2], [9.025, .025, 1.8],
                      [-4.025, .3, .4], [1.025, 3.025, .3],
                      [2.025, -3.025, .2]])
    duplicated = np.repeat(cloud, 32, axis=0)
    duplicated[:, 2] = np.tile(np.linspace(.1, 2., 32), len(cloud))
    a, b = (GridMapper(.05, (24., 12.), (0., 0.)) for _ in range(2))
    a.update(cloud, (.025, .025))
    b.update(duplicated, (.025, .025))
    np.testing.assert_array_equal(a.logodds, b.logodds)
    a.update(cloud, (.025, .025))
    b.update(duplicated, (.025, .025))
    np.testing.assert_array_equal(a.logodds, b.logodds)
    assert value_at(a, cloud[0, :2]) == pytest.approx(2. * L_OCC)
    assert a.updates == b.updates == 2


def test_endpoint_takes_priority_over_another_ray_in_same_frame():
    mapper = GridMapper(.1, (12., 4.), (0., 0.))
    # The longer ray has a different bearing bin, but passes through the near
    # hit's cell.  That cell must receive a single hit, without a free decrement.
    mapper.update([[2.05, .05, .2], [5.05, .15, .8]], (.05, .05))
    assert value_at(mapper, (2.05, .05)) == pytest.approx(L_OCC)
    assert value_at(mapper, (5.05, .15)) == pytest.approx(L_OCC)
    assert value_at(mapper, (.55, .05)) == pytest.approx(L_FREE)


def test_dense_ray_sampling_does_not_multiply_log_odds():
    a, b = (GridMapper(.05, (28., 4.), (0., 0.)) for _ in range(2))
    a.update([[12.025, .025, .3]], (.025, .025), samples=1)
    b.update([[12.025, .025, .3]], (.025, .025), samples=5000)
    np.testing.assert_array_equal(a.logodds, b.logodds)


def test_ray_clipping_handles_far_outside_origin_and_endpoint():
    mapper = GridMapper(.05, (4., 4.), (0., 0.))
    mapper.update([[1e6, .025, .4]], (-1e6, .025))
    _, row = mapper.world_to_cell(np.array([0., .025]))
    np.testing.assert_array_equal(mapper.logodds[row], L_FREE)
    assert not mapper.occupied().any()


def test_parallel_ray_outside_map_does_not_clear_boundary():
    mapper = GridMapper(.05, (4., 4.), (0., 0.))
    mapper.update([[1., 2.5, .4]], (-1., 2.5))
    assert not mapper.known().any()


@pytest.mark.parametrize('points', [None, [], [[.1, 0., .2]],
                                  [[np.nan, 1., .3], [1., np.inf, .3], [1., 1., np.nan]]])
def test_empty_self_and_invalid_returns_leave_grid_unchanged(points):
    mapper = GridMapper(.05, (4., 4.), (0., 0.))
    mapper.update(points, (0., 0.))
    assert not mapper.known().any()
    assert mapper.updates == 0


def test_pgm_and_occupancy_grid_keep_original_row_orientation(tmp_path):
    mapper = GridMapper(1., (4., 4.), (0., 0.))
    mapper.update([[.5, 1.5, .3]], (-1.5, -1.5))
    gx, gy = mapper.world_to_cell(np.array([.5, 1.5]))
    message = mapper.to_nav_msgs()
    occupancy = np.asarray(message.data).reshape(mapper.height, mapper.width)
    assert occupancy[gy, gx] == 100
    assert message.info.origin.position.x == -2.
    assert message.info.origin.position.y == -2.
    assert message.info.origin.orientation.w == 1.

    pgm_path, yaml_path = mapper.save(str(tmp_path / 'live_map'))
    pixels = np.asarray(Image.open(pgm_path))
    expected = np.full((mapper.height, mapper.width), 205, dtype=np.uint8)
    expected[mapper.known()] = 254
    expected[mapper.occupied()] = 0
    np.testing.assert_array_equal(pixels, expected[::-1])
    assert pixels[mapper.height - 1 - gy, gx] == 0
    metadata = yaml.safe_load(Path(yaml_path).read_text())
    assert metadata['image'] == Path(pgm_path).name
    assert metadata['origin'] == [-2., -2., 0.]
    assert metadata['resolution'] == 1.


def test_saved_map_roundtrip_keeps_unknown_gray_corridor_blocked(tmp_path):
    from global_planner import GlobalPlanner

    mapper = GridMapper(.1, (6., 3.), (3., 1.5))
    mapper.logodds[:] = 4.
    mapper.logodds[3:27, 3:57] = -4.
    mapper.logodds[3:27, 29:31] = 0.
    _, metadata = mapper.save(str(tmp_path / 'online_map'))
    loaded = GlobalPlanner(metadata, inflation_radius=.2)

    assert loaded.is_free((1., 1.5)) and loaded.is_free((5., 1.5))
    assert loaded.obstacle[10, 29]
    assert loaded.plan((1., 1.5), (5., 1.5)) is None
    assert np.asarray(mapper.to_nav_msgs().data).reshape(30, 60)[10, 29] == -1


def test_one_clear_observation_after_a_hit_remains_unknown_in_ros_and_saved_map(tmp_path):
    mapper = GridMapper(.1, (6., 2.), (0., 0.))
    origin, hit, farther = (-2.5, .05), (.05, .05, .3), (2.05, .05, .3)
    mapper.update([hit], origin)
    gx, gy = mapper.world_to_cell(np.asarray(hit[:2]))
    assert mapper.occupied()[gy, gx]
    mapper.update([farther], origin)

    assert mapper.logodds[gy, gx] == pytest.approx(L_OCC + L_FREE)
    assert not mapper.free()[gy, gx] and not mapper.known()[gy, gx]
    grid = np.asarray(mapper.to_nav_msgs().data).reshape(mapper.height, mapper.width)
    assert grid[gy, gx] == -1
    image, _ = mapper.save(str(tmp_path / 'uncertain_hit'))
    assert np.asarray(Image.open(image))[mapper.height - 1 - gy, gx] == 205

    for _ in range(3):
        mapper.update([farther], origin)
    assert mapper.free()[gy, gx]
    assert np.asarray(mapper.to_nav_msgs().data).reshape(mapper.height, mapper.width)[gy, gx] == 0


def test_classified_endpoints_do_not_carve_ground_under_high_returns():
    mapper = GridMapper(.1, (24., 4.), (0., 0.))
    low = np.array([[2.05, .05, .20]])
    far_high = np.array([[9.05, .05, 2.]])
    distant_floor = np.array([[11.05, .05, .02]])
    mapper.update_observations(low, [])
    for _ in range(10):
        mapper.update_observations(far_high, distant_floor)
    assert value_at(mapper, low[0, :2]) == pytest.approx(L_OCC)
    assert mapper.occupied()[mapper.world_to_cell(low[0, :2])[::-1]]
    # Neither the high hit nor the distant floor observation proves the
    # intervening ground free. The low obstacle and unmeasured cells survive.
    assert value_at(mapper, (5.05, .05)) == 0.
    assert value_at(mapper, (1.05, .05)) == 0.
    assert mapper.free()[mapper.world_to_cell(distant_floor[0, :2])[::-1]]


def test_ground_evidence_marks_only_measured_endpoints_and_requires_confirmation():
    mapper = GridMapper(.1, (8., 8.), (0., 0.))
    ground = np.array([[2.05, .05, .01], [-1.05, 2.05, .02]])
    mapper.update_observations([], ground)
    assert not mapper.free().any()
    mapper.update_observations([], ground)
    assert mapper.free().sum() == 2
    assert value_at(mapper, (.05, .05)) == 0.
    assert value_at(mapper, (1.05, .05)) == 0.


def test_atomic_endpoint_frame_deduplicates_and_prioritises_obstacles():
    mapper = GridMapper(.1, (4., 4.), (0., 0.))
    hit, floor = [1.05, .05, .2], [-1.05, .05, .02]
    occupied = np.repeat([hit], 100, axis=0)
    free = np.r_[np.repeat([hit], 100, axis=0), np.repeat([floor], 100, axis=0)]
    mapper.update_observations(occupied, free)
    assert value_at(mapper, hit[:2]) == pytest.approx(L_OCC)
    assert value_at(mapper, floor[:2]) == pytest.approx(L_FREE)
    mapper.update_observations(occupied, free)
    assert value_at(mapper, hit[:2]) == pytest.approx(2.*L_OCC)
    assert value_at(mapper, floor[:2]) == pytest.approx(2.*L_FREE)
    assert mapper.updates == 2


def test_empty_invalid_and_outside_classified_endpoints_do_not_update_grid():
    mapper = GridMapper(.1, (4., 4.), (0., 0.))
    mapper.update_observations(None, [])
    mapper.update_observations([[1e9, 0., .4], [np.nan, .5, .3]],
                               [[.5, np.inf, .01], [0., 0., np.nan]])
    assert not mapper.known().any()
    assert mapper.updates == 0


def observation_cloud(rows, width=None, bigendian=False):
    values = np.asarray(rows, dtype=np.float32).reshape(-1, 4)
    width = len(values) if width is None else width
    height = len(values)//width
    point_step, row_step = 20, width*20+12
    raw = bytearray(height*row_step)
    dtype = np.dtype({'names':['x','y','z','evidence'],
                     'formats':[('>f4' if bigendian else '<f4')]*4,
                     'offsets':[0,4,8,12], 'itemsize':point_step})
    target = np.ndarray((height,width), dtype=dtype, buffer=raw,
                        strides=(row_step,point_step))
    for column,name in enumerate(('x','y','z','evidence')):
        target[name] = values[:,column].reshape(height,width)
    message = PointCloud2()
    message.header.frame_id = 'map'
    message.header.stamp.sec = 1
    message.height, message.width = height, width
    message.point_step, message.row_step = point_step, row_step
    message.is_bigendian = bigendian
    # Field order need not be the byte-layout order.
    message.fields = [PointField(name=name,offset=offset,datatype=PointField.FLOAT32,count=1)
                      for name,offset in [('evidence',12),('z',8),('x',0),('y',4)]]
    message.data = bytes(raw)
    return message


@pytest.mark.parametrize('bigendian', [False,True])
def test_classified_decoder_handles_padded_rows_points_and_endianness(bigendian):
    message = observation_cloud([[1.,2.,.3,1.],[3.,4.,.02,0.],
                                 [5.,6.,.4,1.],[7.,8.,.03,0.]],width=2,bigendian=bigendian)
    occupied,free = decode_observations(message)
    np.testing.assert_allclose(occupied,[[1.,2.,.3],[5.,6.,.4]])
    np.testing.assert_allclose(free,[[3.,4.,.02],[7.,8.,.03]])


def test_classified_decoder_discards_nonfinite_points_and_unrecognised_evidence():
    message = observation_cloud([[1.,2.,.3,1.],[3.,4.,.02,0.],
                                 [5.,6.,.4,.5],[7.,8.,.03,np.nan],
                                 [np.nan,1.,.3,0.],[1.,2.,np.inf,1.]])
    occupied,free = decode_observations(message)
    np.testing.assert_allclose(occupied,[[1.,2.,.3]])
    np.testing.assert_allclose(free,[[3.,4.,.02]])


@pytest.mark.parametrize('defect', ['missing_label','datatype','field_bounds','row_bounds','truncated'])
def test_classified_decoder_rejects_malformed_or_unclassified_clouds(defect):
    message = observation_cloud([[1.,2.,.3,1.],[3.,4.,.02,0.]],width=1)
    if defect == 'missing_label':
        message.fields = [field for field in message.fields if field.name!='evidence']
    elif defect == 'datatype':
        message.fields[0].datatype = PointField.UINT32
    elif defect == 'field_bounds':
        message.fields[0].offset = message.point_step-2
    elif defect == 'row_bounds':
        message.row_step = message.point_step-1
    else:
        message.data = message.data[:message.row_step]
    assert decode_observations(message) is None


def test_ros_consumer_uses_only_classified_map_endpoints_without_ray_fallback():
    node = object.__new__(MapBuilderNode)
    node.mapper = GridMapper(.1, (8., 4.), (0., 0.))
    node.mapper.update = Mock(side_effect=AssertionError('3D rays must not carve free ground'))
    node.map_frame = 'map'
    node.last_cloud = node.last_observation_stamp = None
    node.cloud_period = .15
    clock = SimpleNamespace(nanoseconds=1_000_000_000)
    node.get_clock = Mock(return_value=SimpleNamespace(now=lambda:clock))
    node.get_logger = Mock(return_value=Mock())
    message = observation_cloud([[2.05,.05,.02,0.],[3.05,.05,1.,1.]])
    node.on_observations(message)
    # Same-frame delivery retries cannot multiply confidence.
    clock.nanoseconds += 1_000_000_000
    node.on_observations(message)
    assert node.mapper.updates == 1
    assert value_at(node.mapper,(2.05,.05)) == pytest.approx(L_FREE)
    assert value_at(node.mapper,(1.05,.05)) == 0.
    message.header.stamp.sec = 2
    node.on_observations(message)
    assert node.mapper.updates == 2
    assert node.mapper.free().sum() == 1
    assert node.mapper.occupied().sum() == 1

    message.header.frame_id = 'sensor'
    clock.nanoseconds += 1_000_000_000
    node.on_observations(message)
    message.header.frame_id = 'map'
    message.header.stamp.sec = 3
    message.fields = [field for field in message.fields if field.name!='evidence']
    node.on_observations(message)
    assert node.mapper.updates == 2
    node.mapper.update.assert_not_called()


def test_consumer_rejects_stale_future_and_out_of_order_frames_and_recovers_clock_jump():
    node=object.__new__(MapBuilderNode)
    node.mapper=GridMapper(.1,(8.,4.),(0.,0.))
    node.map_frame='map'
    node.last_cloud=node.last_observation_stamp=node.last_clock=None
    node.cloud_period=.15
    clock=SimpleNamespace(nanoseconds=10_000_000_000)
    node.get_clock=Mock(return_value=SimpleNamespace(now=lambda:clock))
    node.get_logger=Mock(return_value=Mock())
    message=observation_cloud([[2.,0.,0.,0.]])
    for stamp in (8,11):
        message.header.stamp.sec=stamp
        node.on_observations(message)
    assert node.mapper.updates==0
    message.header.stamp.sec=10
    node.on_observations(message)
    assert node.mapper.updates==1
    clock.nanoseconds=10_400_000_000
    message.header.stamp.nanosec=300_000_000
    node.on_observations(message)
    assert node.mapper.updates==2
    clock.nanoseconds=10_600_000_000
    message.header.stamp.nanosec=200_000_000
    node.on_observations(message)
    assert node.mapper.updates==2
    clock.nanoseconds=2_000_000_000
    message.header.stamp.sec,message.header.stamp.nanosec=2,0
    node.on_observations(message)
    assert node.mapper.updates==3


def test_reset_immediately_publishes_unknown_map_before_new_measurements():
    node=object.__new__(MapBuilderNode)
    node.mapper=GridMapper(.1,(4.,4.),(0.,0.))
    node.mapper.update_observations([[1.,0.,.3]],[[0.,0.,0.]])
    node.last_cloud,node.last_observation_stamp,node.last_clock=10.,(10,0),10.
    node.get_logger=Mock(return_value=Mock())
    node.publish_map=Mock()
    node.on_reset(None)
    assert not node.mapper.known().any()
    assert node.last_cloud is node.last_observation_stamp is node.last_clock is None
    node.publish_map.assert_called_once()
