"""Run actual final command/handoff methods without ROS context or publishers."""
from collections import deque
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

import neupan_ros2_bridge as bridge_module
from neupan_ros2_bridge import NeuPANBridge
from global_planner import GlobalPlanner
from local_grid import LocalGrid
from test_bridge_handoff import PlannerStub, external_path


@pytest.fixture
def bridge(monkeypatch):
    node = object.__new__(NeuPANBridge)
    node.global_planner = None
    node.local_grid = LocalGrid(.1,(10.,10.),(0.,0.))
    ys = (np.arange(100)+.5)*.1-5.
    node.local_grid.update(np.vstack([np.full(100,.05),ys,np.full(100,.25)]),1_800_000_000.)
    node.parameters = {'local_guard_enabled':True,'local_guard_margin':.30,
        'local_guard_update_interval':.20,'map_guard_enabled':True,'map_guard_margin':.30}
    node.get_parameter = lambda name:SimpleNamespace(value=node.parameters[name])
    node.wall_time,node.monotonic_time = 1_800_000_000.,10.
    node.get_clock = Mock(return_value=SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=int(node.monotonic_time*1e9))))
    monkeypatch.setattr(bridge_module.time,'time',lambda:node.wall_time)
    monkeypatch.setattr(bridge_module.time,'monotonic',lambda:node.monotonic_time)
    node.robot_state = np.array([[-.65],[0.],[0.]])
    node.robot_velocity_world = np.zeros(2)
    node.omni,node.align_yaw,node.chassis_mode = True,False,'velocity'
    node.max_linear,node.max_angular,node.lateral_deadband = 3.,0.,0.
    node.max_linear_accel,node.max_angular_accel,node.cmd_filter_tau = 0.,0.,0.
    node._filtered_cmd,node._filtered_cmd_yaw = np.zeros(3),None
    node._last_cmd_time,node._last_action = 0.,(0.,0.)
    node._cmd_history,node._pose_history = deque(),deque()
    node.box_length,node.box_width = .6,.5
    node._map_guard_count,node._local_guard_count = 0,0
    node.cmd_pub = Mock()
    node.planner = PlannerStub()
    node._unfreeze_route,node.get_logger = Mock(),Mock(return_value=Mock())
    return node


def published_world(node):
    msg = node.cmd_pub.publish.call_args.args[0]
    c,s = math.cos(node.robot_state[2,0]),math.sin(node.robot_state[2,0])
    return np.array([c*msg.twist.linear.x-s*msg.twist.linear.y,
                     s*msg.twist.linear.x+c*msg.twist.linear.y])


@pytest.mark.parametrize('yaw',[0.,math.pi/2,math.pi])
def test_live_guard_brakes_in_world_frame_at_arbitrary_body_heading(bridge,yaw):
    bridge.robot_state[2,0] = yaw
    bridge._publish_action(np.array([[1.8],[.6]]))
    actual = published_world(bridge)
    assert abs(actual[0]) < 1e-9
    assert actual[1] == pytest.approx(.6)
    assert bridge._local_guard_count == 1 and bridge._map_guard_count == 0
    assert bridge.global_planner is None
    np.testing.assert_allclose(bridge._filtered_cmd[:2],
        [math.sin(yaw)*.6,math.cos(yaw)*.6],atol=1e-9)


def test_external_route_handoff_cannot_reintroduce_unsafe_filtered_velocity(bridge):
    bridge.cmd_filter_tau = 1.
    bridge._filtered_cmd = np.array([1.8,.6,0.])
    bridge._filtered_cmd_yaw = 0.
    bridge._last_cmd_time = bridge.monotonic_time-.05
    warm = bridge.planner.cur_vel_array.copy()
    bridge.initial_path_callback(external_path())
    np.testing.assert_array_equal(bridge.planner.cur_vel_array,warm)
    bridge._publish_action(np.zeros((2,1)))
    velocity = published_world(bridge)
    assert velocity[0] == 0. and velocity[1] > .5
    assert bridge._filtered_cmd[0] == 0.
    assert bridge._manual_path and bridge.global_planner is None
    assert bridge._local_guard_count == 1


def test_live_guard_snapshot_cache_refreshes_and_expires_recent_hits(bridge,monkeypatch):
    factory = Mock(wraps=GlobalPlanner.from_obstacle_mask)
    monkeypatch.setattr(GlobalPlanner,'from_obstacle_mask',factory)
    first,_ = bridge._live_velocity_guard()
    bridge.monotonic_time += .1
    bridge.wall_time += .1
    same,_ = bridge._live_velocity_guard()
    assert same is first and factory.call_count == 1
    bridge.monotonic_time += .11
    bridge.wall_time += .11
    fresh,_ = bridge._live_velocity_guard()
    assert fresh is not first and factory.call_count == 2
    bridge.monotonic_time += 7.
    bridge.wall_time += 7.
    expired,_ = bridge._live_velocity_guard()
    assert not expired.obstacle.any()


def test_rolling_grid_replacement_invalidates_cached_guard_immediately(bridge):
    first,_ = bridge._live_velocity_guard()
    bridge.local_grid = LocalGrid(.1,(10.,10.),(2.,3.))
    second,_ = bridge._live_velocity_guard()
    assert second is not first
    np.testing.assert_allclose(second.origin,[-3.,-2.])


@pytest.mark.parametrize('enabled',[True,False])
def test_pgm_branch_never_applies_local_guard_as_a_second_constraint(bridge,enabled):
    bridge.global_planner = SimpleNamespace(constrain_velocity=Mock(return_value=np.array([.2,.4])))
    bridge._live_velocity_guard = Mock(side_effect=AssertionError('PGM double-guarded'))
    bridge.parameters['map_guard_enabled'] = enabled
    bridge._publish_action(np.array([[1.],[.6]]))
    np.testing.assert_allclose(published_world(bridge),[.2,.4] if enabled else [1.,.6])
    assert bridge.global_planner.constrain_velocity.call_count == int(enabled)
    bridge._live_velocity_guard.assert_not_called()
    assert bridge._local_guard_count == 0


def test_disabled_live_guard_does_not_change_command_or_route_owner(bridge):
    bridge.parameters['local_guard_enabled'] = False
    bridge._live_velocity_guard = Mock(side_effect=AssertionError('disabled guard built'))
    bridge._publish_action(np.array([[1.],[.6]]))
    np.testing.assert_allclose(published_world(bridge),[1.,.6])
    bridge._live_velocity_guard.assert_not_called()
    assert bridge.global_planner is None and bridge._local_guard_count == 0


def test_blocked_command_reports_guard_and_recovers_when_moving_away(bridge):
    bridge.failed, bridge.arrived, bridge._escape = False, False, None
    bridge.planner.initial_path = [np.zeros((3, 1))]
    bridge._publish_action(np.array([[.6], [0.]]))
    np.testing.assert_array_equal(published_world(bridge), [0., 0.])
    assert bridge._mode() == 'blocked'
    assert bridge._motion_block_reason == 'local_obstacle_guard'

    bridge._publish_action(np.array([[-.6], [0.]]))
    assert published_world(bridge)[0] < 0.
    assert bridge._mode() == 'driving'
    assert bridge._motion_block_reason is None


def test_stop_and_failure_do_not_retain_blocked_mode(bridge):
    bridge.failed, bridge.arrived, bridge._escape = False, False, None
    bridge.planner.initial_path = [np.zeros((3, 1))]
    bridge._publish_action(np.array([[.6], [0.]]))
    assert bridge._mode() == 'blocked'
    bridge.failed = True
    assert bridge._mode() == 'failed'
    bridge._publish_stop(force_velocity=True)
    assert bridge._motion_block_reason is None


@pytest.mark.parametrize('reason',['local_obstacle_guard','map_obstacle_guard'])
def test_guard_stop_replans_without_open_loop_escape(bridge,reason):
    bridge._manual_path = False
    bridge._motion_block_reason = reason
    bridge._stuck_since = bridge._stalled_since = 1.
    bridge._update_reference_path = Mock()
    bridge._recover = Mock(side_effect=AssertionError('guard must stay active'))
    bridge._check_progress(10.)
    bridge._check_progress(10.2)
    bridge._update_reference_path.assert_called_once_with(reason='safety guard blocked',force=True)
    assert bridge._stuck_since is None and bridge._stalled_since is None
    bridge._recover.assert_not_called()


def test_smoothed_path_does_not_cut_obstacle_corner(bridge):
    bridge.local_inflation = 0.
    bridge.local_grid = LocalGrid(.05,(6.,6.),(0.,0.))
    obstacle = np.array([[.05],[.05],[.3]])
    bridge.local_grid.update(obstacle,bridge.wall_time)
    # Both original legs are free; rounding the inside corner crosses the cell.
    path = [[-.5,.125,0.],[.125,.125,0.],[.125,-.5,0.]]
    assert all(bridge._segment_clear(a,b) for a,b in zip(path,path[1:]))
    rounded = bridge._smooth_path(path,spacing=.35)
    assert all(bridge._segment_clear(a,b) for a,b in zip(rounded,rounded[1:]))


@pytest.mark.parametrize('source', ['local', 'map'])
def test_final_rotation_envelope_is_not_expanded_by_another_diagonal(bridge, source):
    bridge.box_length = bridge.box_width = .6
    bridge.footprint_radius = .30
    bridge.parameters['local_guard_margin'] = bridge.parameters['map_guard_margin'] = 0.
    guard = Mock()
    guard.constrain_velocity = Mock(side_effect=lambda p, cmd, measured, **kw: cmd)
    if source == 'map':
        bridge.global_planner = guard
    else:
        bridge._live_velocity_guard = lambda: (guard, .2)
    bridge._publish_action(np.array([[.1], [0.]]))
    assert guard.constrain_velocity.call_args.kwargs['footprint_radius'] == pytest.approx(.30)
    # Sensor/cache latency and braking remain part of the dynamic stop distance.
    assert guard.constrain_velocity.call_args.kwargs['reaction_time'] >= .15
