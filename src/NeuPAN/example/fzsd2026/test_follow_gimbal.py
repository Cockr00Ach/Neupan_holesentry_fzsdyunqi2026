"""Command-frame and heading-ownership regressions; no ROS context is started."""
from collections import deque
import math
from pathlib import Path as FilePath
import shutil
import subprocess
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rmoss_interfaces.msg import ChassisCmd, Gimbal
from std_msgs.msg import Empty

from neupan_ros2_bridge import NeuPANBridge
from test_bridge_handoff import PlannerStub, external_path


def rotate(angle, vector):
    c,s = math.cos(angle),math.sin(angle)
    return np.array([c*vector[0]-s*vector[1],s*vector[0]+c*vector[1]])


@pytest.fixture
def follower():
    node = object.__new__(NeuPANBridge)
    node.chassis_mode = 'follow_gimbal'
    node.gimbal_state_timeout = .4
    node._gimbal_yaw,node._gimbal_received_at = .6,10.
    node._follow_suspended = False
    node._last_chassis_type = ChassisCmd.VELOCITY
    node.now_seconds = 10.
    node.get_clock = Mock(return_value=SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=int(node.now_seconds*1e9))))
    node.get_logger = Mock(return_value=Mock())
    node.robot_state = np.array([[0.],[0.],[.9]])
    node.omni,node.align_yaw = True,False
    node.max_linear,node.max_angular = 2.,1.5
    node.align_yaw_gain,node.lateral_deadband = 1.5,0.
    node.cmd_filter_tau,node.max_linear_accel,node.max_angular_accel = 0.,0.,0.
    node._filtered_cmd = np.zeros(3)
    node._filtered_cmd_yaw,node._last_cmd_time = None,0.
    node._cmd_history,node._pose_history = deque(),deque()
    node._last_action = (0.,0.)
    node.global_planner = None
    node.failed,node.arrived,node.goal = False,False,None
    node.cmd_pub = Mock()
    node.planner = PlannerStub()
    node._unfreeze_route = Mock()
    node._update_reference_path = Mock(return_value=True)
    node.publish_status = Mock()
    return node


def wire(node):
    return node.cmd_pub.publish.call_args.args[0]


@pytest.mark.parametrize('body_yaw,joint_yaw',[
    (0.,0.),(.9,.6),(-2.4,-.8),(math.pi,math.pi/2),(-math.pi/2,-math.pi/2),
])
@pytest.mark.parametrize('world',[(1.,0.),(0.,-1.),(-.5,.7)])
def test_follow_message_reconstructs_world_velocity_at_arbitrary_body_and_head_angles(
        follower,body_yaw,joint_yaw,world):
    follower.robot_state[2,0] = body_yaw
    follower._gimbal_yaw = joint_yaw
    follower._publish_action(np.asarray(world).reshape(2,1))
    msg = wire(follower)
    assert msg.type == ChassisCmd.FOLLOW_GIMBAL
    assert msg.twist.angular.z == 0.
    # Compose the public message contract, not the bridge's private state:
    # gimbal-relative velocity -> body -> world.
    world_actual = rotate(body_yaw+joint_yaw,[msg.twist.linear.x,msg.twist.linear.y])
    np.testing.assert_allclose(world_actual,world,atol=1e-12)


def test_follow_heading_cannot_be_overridden_by_travel_alignment(follower):
    follower.align_yaw = True  # also defend against a legacy/live caller
    follower._publish_action(np.array([[0.],[1.]]))
    msg = wire(follower)
    assert msg.twist.angular.z == 0.
    np.testing.assert_allclose(rotate(.9+.6,[msg.twist.linear.x,msg.twist.linear.y]),[0.,1.],atol=1e-12)
    follower.align_yaw = False
    follower.live_param_kinds = (('align_yaw',bool),)
    assert follower._apply_live_params({'align_yaw':True}) == {}
    assert follower.align_yaw is False


def test_turning_chassis_reexpresses_filter_history_without_world_side_drift(follower):
    follower.cmd_filter_tau = .5
    follower.max_linear_accel = 1.
    follower._filtered_cmd = np.array([1.,0.,0.])
    follower._filtered_cmd_yaw = 0.
    follower._last_cmd_time = 9.95
    follower.robot_state[2,0] = math.pi/2
    follower._publish_action(np.array([[1.],[0.]]))
    msg = wire(follower)
    np.testing.assert_allclose(
        rotate(math.pi/2+.6,[msg.twist.linear.x,msg.twist.linear.y]),[1.,0.],atol=1e-12)
    assert np.linalg.norm(follower._filtered_cmd[:2]) == pytest.approx(1.)


def test_guard_receives_world_velocity_before_follow_wire_conversion(follower):
    follower.global_planner = SimpleNamespace(constrain_velocity=Mock(return_value=np.array([.2,.3])))
    follower.get_parameter = lambda key:SimpleNamespace(value={'map_guard_enabled':True,'map_guard_margin':.3}[key])
    follower.robot_velocity_world = np.zeros(2)
    follower.box_length,follower.box_width,follower._map_guard_count = .6,.5,0
    follower._publish_action(np.array([[1.],[0.]]))
    args = follower.global_planner.constrain_velocity.call_args.args
    np.testing.assert_allclose(args[1],[1.,0.],atol=1e-12)
    msg = wire(follower)
    np.testing.assert_allclose(rotate(.9+.6,[msg.twist.linear.x,msg.twist.linear.y]),[.2,.3],atol=1e-12)
    assert follower._map_guard_count == 1


@pytest.mark.parametrize('received,now,reason',[
    (None,10.,'waiting_for_gimbal_state'),
    (9.5,10.,'gimbal_state_stale'),
    (11.,10.,'gimbal_state_stale'),
])
def test_missing_stale_or_clock_reset_head_state_stops_all_axes(follower,received,now,reason):
    follower._gimbal_received_at,follower.now_seconds = received,now
    follower._publish_action(np.array([[1.],[1.]]))
    msg = wire(follower)
    assert follower._follow_state() == reason
    assert msg.type == ChassisCmd.VELOCITY
    assert [msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z] == [0.,0.,0.]
    assert not follower._cmd_history


def test_gimbal_callback_accepts_real_zero_and_rejects_nonfinite_angle(follower):
    follower.gimbal_state_callback(Gimbal(yaw=0.,pitch=0.))
    assert follower._gimbal_yaw == 0.
    assert follower._follow_state() == 'ready'
    follower.gimbal_state_callback(Gimbal(yaw=float('nan'),pitch=0.))
    assert follower._follow_state() == 'waiting_for_gimbal_state'
    follower._publish_stop()
    assert wire(follower).type == ChassisCmd.VELOCITY


def test_normal_arrival_stop_keeps_follow_and_safety_stop_temporarily_overrides_it(follower):
    follower.arrived = True
    follower._publish_stop()
    assert wire(follower).type == ChassisCmd.FOLLOW_GIMBAL
    assert wire(follower).twist.linear.x == wire(follower).twist.linear.y == 0.
    follower._publish_stop(force_velocity=True)
    assert wire(follower).type == ChassisCmd.VELOCITY
    assert not follower._follow_suspended
    follower._publish_action(np.array([[.3],[0.]]))
    assert wire(follower).type == ChassisCmd.FOLLOW_GIMBAL


@pytest.mark.parametrize('resume', ['goal','external_path'])
def test_cancel_stops_follow_until_a_new_motion_task_explicitly_resumes(follower,resume):
    follower.cancel_callback(Empty())
    assert follower._follow_suspended
    assert wire(follower).type == ChassisCmd.VELOCITY
    follower._publish_stop()
    assert wire(follower).type == ChassisCmd.VELOCITY
    if resume == 'goal':
        follower.set_goal(np.array([[3.],[2.],[0.]]))
    else:
        follower.initial_path_callback(external_path())
    assert not follower._follow_suspended
    follower._publish_action(np.array([[.3],[0.]]))
    assert wire(follower).type == ChassisCmd.FOLLOW_GIMBAL


def test_velocity_mode_stays_body_fixed_without_any_gimbal_state(follower):
    follower.chassis_mode = 'velocity'
    follower._gimbal_yaw = follower._gimbal_received_at = None
    follower._publish_action(np.array([[.4],[-.8]]))
    msg = wire(follower)
    assert msg.type == ChassisCmd.VELOCITY
    np.testing.assert_allclose(rotate(.9,[msg.twist.linear.x,msg.twist.linear.y]),[.4,-.8],atol=1e-12)
    assert msg.twist.angular.z == 0.


@pytest.fixture(scope='module')
def limiter_executable(tmp_path_factory):
    here = FilePath(__file__).resolve().parent
    include = here.parents[3]/'src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_base/include'
    compiler = shutil.which('c++')
    if compiler is None or not (include/'rmoss_gz_base/follow_yaw_limiter.hpp').is_file():
        pytest.skip('production C++ header/compiler is unavailable outside the ROS workspace')
    executable = tmp_path_factory.mktemp('follow_yaw_limiter')/'limiter'
    subprocess.run([compiler,'-std=c++14','-O2','-Wall','-Wextra','-Werror',
                    '-I',str(include),str(here/'test_follow_yaw_limiter.cpp'),'-o',str(executable)],
                   check=True,capture_output=True,text=True)
    return executable


@pytest.mark.parametrize('scenario',[
    'speed_and_slew','paused_clock','clock_jumps','mode_reentry','invalid_pid_output',
])
def test_production_follow_limiter_clock_and_command_bounds(limiter_executable,scenario):
    subprocess.run([str(limiter_executable),scenario],check=True,capture_output=True,text=True)

