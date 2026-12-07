"""Scene display must preserve floors independently from collision inputs."""
from types import SimpleNamespace
import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField
from web import web_server as web


def cloud(points, frame='map'):
    values = np.asarray(points, dtype='<f4').reshape(-1, 3)
    message = PointCloud2()
    message.header.frame_id = frame
    message.height, message.width = 1, len(values)
    message.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate(('x', 'y', 'z'))]
    message.point_step, message.row_step = 12, 12*len(values)
    message.data = values.tobytes()
    return message


@pytest.fixture
def store(monkeypatch):
    value = web.Store()
    monkeypatch.setattr(web, 'STORE', value)
    return value


def test_scene_keeps_floor_and_overhead_separate_from_obstacles(store):
    store.update(cloud=[[1., 0., .2]])
    web.WebBridge.on_scene(None, cloud([[0, 0, 0], [2, 0, 2.5]]))
    data = store.snapshot()
    assert data['scene'] == [[0., 0., 0.], [2., 0., 2.5]]
    assert data['cloud'] == [[1., 0., .2]]
    assert data['scene_received_at'] > 0


def test_scene_refuses_unknown_frame_and_bounds_payload(store):
    web.WebBridge.on_scene(None, cloud([[0, 0, 0]], 'front_mid360'))
    assert 'scene' not in store.snapshot()
    web.WebBridge.on_scene(None, cloud(np.ones((10000, 3))))
    assert 0 < len(store.snapshot()['scene']) <= 4000


def test_empty_scene_clears_previous_display(store):
    web.WebBridge.on_scene(None, cloud([[0, 0, 0]]))
    web.WebBridge.on_scene(None, cloud([]))
    assert store.snapshot()['scene'] == []


def test_production_scene_keeps_floor_and_ceiling_without_changing_collision_band():
    from collections import deque
    from unittest.mock import Mock
    from neupan_ros2_bridge import NeuPANBridge
    params = dict(expected_points_frame='neupan_sensor', raw_mounted_points=False,
                  points_body_filtered=True, fit_local_ground=False)
    points = np.array([[1., 0., -.506], [2., 0., 2.5-.506], [3., 0., .2-.506]])
    publisher = Mock()
    node = SimpleNamespace(
        robot_state=np.zeros((3, 1)), map_frame='map', scene_cloud_pub=publisher,
        get_parameter=lambda key: SimpleNamespace(value=params[key]),
        _read_points=lambda _: points.T,
        _scan_pose_history=deque([(1., 2., 3., np.pi/2, 0., 0., 0.)]),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_010_000_000)),
        _cloud_count=0, lidar_height=.506, ground_clearance=.04, max_range=12.,
        mapping_observations_pub=None, box_length=.6, box_width=.5, box_height=.5,
        self_margin=.02, max_points=900, obstacle_points=None, _update_local_grid=Mock())
    message = cloud(points, 'neupan_sensor')
    message.header.stamp.sec = 1
    NeuPANBridge.pointcloud_callback(node, message)
    display = publisher.publish.call_args.args[0]
    assert display.header.frame_id == 'map' and display.header.stamp.sec == 1
    np.testing.assert_allclose(web.decode_xyz(display), [[2,4,0], [2,5,2.5], [2,6,.2]], atol=1e-6)
    np.testing.assert_allclose(node.obstacle_points, [[2.], [6.], [.2]])
