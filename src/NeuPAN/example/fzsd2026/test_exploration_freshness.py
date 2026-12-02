"""Sensor source timestamps and automatic waits, without starting ROS nodes."""
import array
import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from autonomous_mapper import ExplorerAction, create_ros_node
from exploration_freshness import ExplorationFreshness


def stamp(value):
    seconds = int(value)
    return SimpleNamespace(sec=seconds,nanosec=round((value-seconds)*1e9))


def map_message(value):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=stamp(value),frame_id='map'),
        info=SimpleNamespace(height=30,width=30,resolution=.1,
            origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.),
                                   orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))),
        data=array.array('b',np.zeros(900,dtype=np.int8).tobytes()))


def odom_message(value,x=1.5,y=1.5):
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp(value)),
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x,y=y))))


def bridge_message(**kwargs):
    data={'mode':'idle','goal':None,'measured_speed':0.}
    data.update(kwargs)
    return SimpleNamespace(data=json.dumps(data))


@pytest.fixture
def node(monkeypatch):
    # create_ros_node imports Node locally. Replace only the graph/context
    # surface; execute its actual callbacks and controller control methods.
    import rclpy.node

    class FakeNode:
        def __init__(self,*args):
            self.parameters={}
            self.time=100.
            self.logger=Mock()

        def declare_parameter(self,name,value):
            self.parameters[name]=value

        def get_parameter(self,name):
            return SimpleNamespace(value=self.parameters[name])

        def create_publisher(self,*args):
            return Mock()

        def create_subscription(self,*args):
            return Mock()

        def create_timer(self,*args):
            return Mock()

        def get_clock(self):
            return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=round(self.time*1e9)))

        def get_logger(self):
            return self.logger

    monkeypatch.setattr(rclpy.node,'Node',FakeNode)
    result=create_ros_node()
    result.on_map(map_message(100.))
    result.on_odom(odom_message(100.))
    result.on_bridge(bridge_message())
    result.engine.control('start',100.)
    result.engine.tick=Mock(return_value=ExplorerAction())
    return result


def enter_map_wait(node):
    node.time=109.
    node.on_odom(odom_message(109.))
    node.on_bridge(bridge_message())
    node.select()
    assert node.engine.mode=='paused'
    assert node.engine.reason=='occupancy_map_stale'
    assert node.freshness.waiting_reason=='occupancy_map_stale'
    node.engine.tick.assert_not_called()


def test_recent_source_frame_is_fresh_even_when_its_callback_waited_in_a_queue():
    freshness=ExplorationFreshness()
    freshness.observe_clock(110.)
    assert freshness.accept('map',109.5,110.)
    assert freshness.accept('odom',109.8,110.)
    assert freshness.reason(110.) is None


def test_old_replayed_frames_do_not_extend_freshness():
    freshness=ExplorationFreshness()
    assert freshness.accept('map',100.,100.)
    assert freshness.accept('odom',100.,100.)
    assert not freshness.accept('map',100.,107.)
    assert freshness.accept('odom',109.,109.)
    assert not freshness.accept('map',100.,109.)
    assert freshness.reason(109.)=='occupancy_map_stale'
    assert not freshness.accept('map',110.,109.)
    assert freshness.source['map']==100.


def test_true_map_loss_cancels_and_fresh_source_recovers_without_old_goal(node):
    node.engine.active=object()
    enter_map_wait(node)
    assert node.engine.active is None and node.cancel_pub.publish.call_count==1
    node.on_map(map_message(100.))  # a late callback is still an old frame
    node.select()
    assert node.engine.mode=='paused'
    node.on_map(map_message(109.))
    node.select()
    assert node.engine.mode=='exploring'
    assert node.engine.reason=='sensor_streams_recovered'
    assert node.engine.active is None and node.freshness.waiting_reason is None
    node.engine.tick.assert_not_called()
    node.select()
    node.engine.tick.assert_called_once()


@pytest.mark.parametrize('command',['pause','manual','stop'])
def test_user_control_clears_automatic_recovery_intent(node,command):
    enter_map_wait(node)
    node.on_control(SimpleNamespace(data=command))
    node.on_map(map_message(109.))
    node.on_bridge(bridge_message())
    node.select()
    assert node.freshness.waiting_reason is None
    assert node.engine.mode==('idle' if command=='stop' else 'paused')
    assert node.engine.reason=={'pause':'paused_by_user','manual':'manual_override',
                               'stop':'stopped_by_user'}[command]


def test_map_reset_clears_automatic_recovery_intent(node):
    enter_map_wait(node)
    node.on_map_reset(None)
    node.on_map(map_message(109.))
    node.on_bridge(bridge_message())
    node.select()
    assert node.freshness.waiting_reason is None and node.engine.mode=='paused'


@pytest.mark.parametrize('bridge',[
    {'mode':'navigating','goal':[2.,2.],'measured_speed':0.},
    {'mode':'idle','goal':[2.,2.],'measured_speed':0.},
    {'mode':'idle','goal':None,'measured_speed':.2},
    {'mode':'idle','goal':None,'measured_speed':float('nan')},
])
def test_recovery_requires_fresh_idle_cancel_ack_and_actual_stop(node,bridge):
    enter_map_wait(node)
    node.on_map(map_message(109.))
    node.on_bridge(bridge_message(**bridge))
    node.select()
    assert node.engine.mode=='paused' and node.freshness.waiting_reason is not None


def test_stale_bridge_cancel_ack_cannot_resume_exploration(node):
    enter_map_wait(node)
    node.time=110.2
    node.on_map(map_message(110.2))
    node.on_odom(odom_message(110.2))
    node.select()
    assert node.engine.mode=='paused'
    node.on_bridge(bridge_message())
    node.select()
    assert node.engine.mode=='exploring'


def test_future_and_out_of_order_frames_do_not_replace_pose_or_grid(node):
    old=node.engine.planner.data.copy()
    node.on_map(map_message(101.))
    node.on_odom(odom_message(101.,x=9.))
    node.on_map(map_message(99.))
    node.on_odom(odom_message(99.,x=8.))
    np.testing.assert_array_equal(node.engine.planner.data,old)
    assert node.pose==(1.5,1.5)
    assert node.last_odom==node.last_map==100.


def test_invalid_map_geometry_does_not_refresh_source_timestamp(node):
    broken=map_message(100.1)
    broken.info.width=31
    node.time=100.1
    node.on_map(broken)
    assert node.freshness.source['map']==100. and node.last_map==100.


def test_expired_sources_after_a_long_search_discard_its_path_and_cancel(node):
    def search(*args):
        node.time=109.
        return ExplorerAction(path=[(1.5,1.5),(2.,2.)])
    node.engine.tick.side_effect=search
    node.select()
    node.path_pub.publish.assert_not_called()
    assert node.cancel_pub.publish.call_count==1
    assert node.engine.mode=='paused' and node.freshness.waiting_reason=='odometry_stale'


def test_clock_rewind_invalidates_old_epoch_and_cannot_auto_resume(node):
    enter_map_wait(node)
    node.time=10.
    node.on_odom(odom_message(10.))
    assert node.freshness.epoch==1
    assert node.freshness.waiting_reason is None
    assert node.engine.planner.data is None and node.engine.active is None
    node.on_map(map_message(10.))
    node.on_bridge(bridge_message())
    node.select()
    assert node.engine.mode=='paused'


def test_clock_rewind_during_search_discards_old_action_without_recovery_token(node):
    def search(*args):
        node.time=10.
        return ExplorerAction(path=[(1.5,1.5),(2.,2.)])
    node.engine.tick.side_effect=search
    node.select()
    node.path_pub.publish.assert_not_called()
    assert node.cancel_pub.publish.call_count==1
    assert node.freshness.waiting_reason is None
    assert node.engine.active is None and node.engine.planner.data is None
