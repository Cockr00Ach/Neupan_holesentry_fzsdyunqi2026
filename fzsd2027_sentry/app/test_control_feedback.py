"""Field regressions: guards must brake, fresh poses must stop a finished goal."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock
import math
import numpy as np
import pytest
from command_direction import preserve_direction
from neupan_ros2_bridge import NeuPANBridge
from test_bridge_local_guard import bridge, published_world
from test_bridge_handoff import PlannerStub, prepare_external_control_cycle
from approach import speed_limit


@pytest.mark.parametrize('yaw',[0.,math.pi/2,-.6])
def test_blocked_forward_command_cannot_turn_into_rightward_slide(bridge,yaw):
    bridge.guard_preserve_direction=True
    bridge.robot_state[2,0]=yaw
    c,s=math.cos(yaw),math.sin(yaw)
    # _publish_action accepts a map-frame MPC command, irrespective of yaw.
    bridge._publish_action(np.array([[1.8],[.6]]))
    np.testing.assert_allclose(published_world(bridge),[0,0],atol=1e-9)
    assert bridge._motion_block_reason=='local_obstacle_guard'


def test_deliberately_parallel_motion_remains_available(bridge):
    bridge.guard_preserve_direction=True
    bridge._publish_action(np.array([[0.],[.6]]))
    np.testing.assert_allclose(published_world(bridge),[0,.6],atol=1e-9)


@pytest.mark.parametrize('yaw', [0., math.pi / 2, -0.6])
@pytest.mark.parametrize('side', [-1., 1.])
def test_side_obstacle_limits_cross_track_speed_after_guard(bridge, yaw, side):
    bridge.robot_state[:, 0] = [0., 0., yaw]
    bridge.footprint_radius = .30
    bridge.planner.ipath = SimpleNamespace(point_index=0)
    bridge.side_obstacle_max_lateral_speed = .20
    bridge._side_obstacle_sample = (bridge.monotonic_time, np.array([[0.], [side * .55]]))
    guard = Mock(return_value=np.array([.30, -side * .40]))
    bridge.global_planner = SimpleNamespace(constrain_velocity=guard)

    bridge._publish_action(np.array([[.45], [-side * .50]]))

    guard.assert_called_once()
    np.testing.assert_allclose(published_world(bridge), [.15, -side * .20], atol=1e-9)
    msg = bridge.cmd_pub.publish.call_args.args[0]
    np.testing.assert_allclose(bridge._filtered_cmd[:2], [msg.twist.linear.x, msg.twist.linear.y])


@pytest.mark.parametrize('age,hit', [(.3, [0., .55]), (.0, [.55, .0]), (.0, [0., .85])])
def test_stale_frontal_or_distant_obstacle_does_not_limit_side_speed(bridge, age, hit):
    bridge.robot_state[:, 0] = [0., 0., 0.]
    bridge.footprint_radius = .30
    bridge.planner.ipath = SimpleNamespace(point_index=0)
    bridge.side_obstacle_max_lateral_speed = .20
    bridge._side_obstacle_sample = (bridge.monotonic_time - age, np.array(hit)[:, None])
    bridge.parameters['local_guard_enabled'] = False

    bridge._publish_action(np.array([[.30], [-.40]]))

    np.testing.assert_allclose(published_world(bridge), [.30, -.40], atol=1e-9)


@pytest.mark.parametrize('desired,safe',[([.4,-.2],[.1,-.2]),([-.4,.2],[-.4,.1]),([.4,.2],[0,.2])])
def test_scalar_projection_preserves_heading_and_never_relaxes_safe_components(desired,safe):
    d=np.asarray(desired);v=preserve_direction(desired,safe)
    assert abs(np.cross(d,v))<1e-10
    assert np.dot(d,v)>=0
    assert np.all(np.abs(v)<=np.abs(safe)+1e-10)


def test_odometry_updates_during_drain_are_not_mixed_with_the_current_batch(bridge):
    bridge._pending_odometry=deque(['a','b'],maxlen=128);seen=[]
    def consume(msg):
        seen.append(msg)
        if msg=='a':bridge.receive_odometry('c')
    bridge.odom_callback=consume
    bridge._consume_pending_odometry()
    assert seen==['a','b'] and list(bridge._pending_odometry)==['c']
    bridge._consume_pending_odometry()
    assert seen==['a','b','c']


def test_pose_received_during_solve_stops_goal_before_any_old_motion_is_published(bridge):
    prepare_external_control_cycle(bridge)
    bridge._publish_stop=Mock()
    bridge._pending_odometry=deque(maxlen=128)
    bridge.robot_speed=.05
    class SolveWithNewPose(PlannerStub):
        def __call__(self,*args):
            bridge.receive_odometry(np.array([[4.9],[0.],[0.]]))
            return super().__call__(*args)
    bridge.planner=SolveWithNewPose()
    bridge.odom_callback=lambda msg:setattr(bridge,'robot_state',msg)
    bridge._control_loop()
    assert bridge.arrived
    bridge._publish_action.assert_not_called()
    bridge._publish_stop.assert_called_once()


def test_inside_goal_at_speed_brakes_instead_of_reapproaching_or_recovering(bridge):
    bridge.goal=np.zeros((3,1));bridge.robot_state=np.array([[.2],[0.],[0.]])
    bridge.goal_tolerance=.35;bridge.robot_speed=.4;bridge.arrived=False
    bridge._publish_stop=Mock()
    assert bridge._stop_at_goal() and not bridge.arrived
    bridge._publish_stop.assert_called_once_with(force_velocity=True,reason='settling_at_goal')
    assert speed_limit(.35,.6,.6,.35,settle_radius=.30)<.18


def test_short_reference_refresh_obeys_replan_interval_before_building_again(bridge,monkeypatch):
    bridge.robot_state=np.zeros((3,1));bridge.goal=np.ones((3,1));bridge._manual_path=False
    bridge._last_replan=100.;bridge.replan_interval=.8
    bridge._build_waypoints=Mock()
    monkeypatch.setattr('neupan_ros2_bridge.time.time',lambda:100.1)
    assert not bridge._update_reference_path(reason='rolling window')
    assert not bridge._update_reference_path(reason='segment finished')
    bridge._build_waypoints.assert_not_called()


def test_waiting_fresh_cloud_is_processed_before_control_stale_stop(bridge):
    prepare_external_control_cycle(bridge)
    bridge._pending_pointcloud=deque([object()],maxlen=12)
    bridge._cloud_stamp=99.
    bridge._publish_stop=Mock()
    bridge.process_pending_pointcloud=Mock(side_effect=lambda:setattr(bridge,'_cloud_stamp',100.))
    bridge._control_loop()
    bridge.process_pending_pointcloud.assert_called_once()
    bridge._publish_stop.assert_not_called()
    bridge._publish_action.assert_called_once()
