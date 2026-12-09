"""Map alignment is an explicit pose command, independent of navigation goals."""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from web import web_server as web


@pytest.mark.parametrize('payload', [None, [], {}, {'x': 1, 'y': 2},
    {'x': 'nan', 'y': 2, 'yaw': 0}, {'x': 1, 'y': 2, 'yaw': 'inf'}])
def test_invalid_pose_never_dispatches(monkeypatch, payload):
    node = Mock()
    monkeypatch.setattr(web, 'NODE', node)
    response = web.app.test_client().post('/api/initialpose', json=payload)
    assert response.status_code == 400
    node.send_initial_pose.assert_not_called()


def test_initial_pose_route_and_node_unavailable(monkeypatch):
    client = web.app.test_client()
    monkeypatch.setattr(web, 'NODE', None)
    pose = dict(x=1.2, y=-3.4, yaw=1.5)
    assert client.post('/api/initialpose', json=pose).status_code == 503
    node = Mock()
    monkeypatch.setattr(web, 'NODE', node)
    assert client.post('/api/initialpose', json=pose).status_code == 200
    node.send_initial_pose.assert_called_once_with(1.2, -3.4, 1.5)
    node.send_goal.assert_not_called()


def test_published_pose_frame_heading_and_cancel():
    from builtin_interfaces.msg import Time
    node = SimpleNamespace(exploration_control=Mock(), cancel_pub=Mock(),
        initial_pose_pub=Mock(), get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=123))))
    web.WebBridge.send_initial_pose(node, 1.2, -3.4, math.pi/2)
    node.cancel_pub.publish.assert_called_once()
    node.exploration_control.assert_called_once_with('manual')
    msg = node.initial_pose_pub.publish.call_args.args[0]
    assert msg.header.frame_id == 'map' and msg.header.stamp.sec == 123
    assert msg.pose.pose.position.x == 1.2 and msg.pose.pose.position.y == -3.4
    assert msg.pose.pose.orientation.z == pytest.approx(math.sin(math.pi/4))
    assert msg.pose.pose.orientation.w == pytest.approx(math.cos(math.pi/4))
