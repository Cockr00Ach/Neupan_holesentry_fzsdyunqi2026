"""External-route ownership regressions against the real bridge methods.

No ROS context, Node constructor, executor or simulator is started.  Only the
bridge's stateful handoff/control methods run on an uninitialised object with
small planner/publisher/clock stubs.
"""
from collections import deque
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty

from neupan_ros2_bridge import NeuPANBridge
from global_planner import GlobalPlanner


class PlannerStub:
    def __init__(self,cartesian=True):
        self.robot = SimpleNamespace(omni_cartesian=cartesian)
        self.cur_vel_array = np.array([[.4,.5,.6],[.1,.2,.3]])
        self.initial_path = [np.array([[0.],[0.],[0.]]),np.array([[5.],[0.],[0.]])]
        self.waypoints = list(self.initial_path)
        self.info = {'arrive':False,'stop':False}
        self.min_distance = .1
        self.collision_threshold = .03
        self.resets = 0

    def update_initial_path_from_waypoints(self,waypoints):
        self.initial_path = [point.copy() for point in waypoints]

    def reset(self):
        self.resets += 1
        self.cur_vel_array = np.zeros_like(self.cur_vel_array)

    def __call__(self,state,points):
        return np.array([[.4],[.1]]),self.info


class ClockTime:
    def __init__(self,seconds=100.):
        self.nanoseconds = int(seconds*1e9)

    def __sub__(self,other):
        return SimpleNamespace(nanoseconds=self.nanoseconds-other.nanoseconds)


@pytest.fixture
def bridge():
    node = object.__new__(NeuPANBridge)
    node.planner = PlannerStub()
    node.get_logger = Mock(return_value=Mock())
    node._unfreeze_route = Mock()
    node._publish_stop = Mock()
    node.publish_status = Mock()
    node._update_reference_path = Mock(return_value=True)
    node._recover = Mock()
    node.arrived,node.failed = True,True
    node._escape = {'until':999.,'vx':-.4}
    node._recoveries,node._detour_attempts = 7,3
    node._got_goal,node._manual_path = False,False
    node._stuck_since,node._stalled_since,node._stop_since = 10.,11.,12.
    node._pose_history = deque([(90.,0.,0.),(99.,0.,0.)])
    node._cmd_history = deque([(90.,1.,0.),(99.,-1.,0.)])
    node.goal = np.array([[99.],[99.],[0.]])
    return node


def external_path():
    message = Path()
    for x,y,yaw in ((0.,0.,0.),(2.,1.,.4),(5.,2.,.8)):
        pose = PoseStamped()
        pose.pose.position.x,pose.pose.position.y = x,y
        pose.pose.orientation.z,pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        message.poses.append(pose)
    return message


def test_certified_live_detour_uses_observed_clearance_and_manual_route_restores_base(bridge):
    bridge.adaptive_route_clearance=True
    bridge.global_planner=SimpleNamespace(origin=np.zeros(2),resolution=.05,width=100,height=100,
                                          distance=np.full((100,100),2.))
    bridge.planner.initial_path=[np.array([[.5],[.5],[0.]]),np.array([[1.],[.5],[0.]])]
    bridge.planner.ipath=SimpleNamespace(point_index=0,interval=.2)
    bridge.planner.update_adjust_parameters=Mock()
    bridge.footprint_radius=.3;bridge.base_ref_speed=bridge.max_linear=1.2
    bridge.adjust_current={'d_min':.15,'d_max':.65};bridge._corridor_adjust=None
    bridge._manual_path=False;bridge._avoid_route=None
    bridge._adapt_corridor_clearance()
    assert bridge._corridor_adjust['d_max']==.65 and bridge._corridor_speed_cap==1.2
    bridge._avoid_route=[(.5,.5),(1.,.5)];bridge._avoid_distance=np.full((100,100),.4)
    bridge._adapt_corridor_clearance()
    assert bridge._corridor_adjust['d_max']<.10 and bridge._corridor_speed_cap<.55
    bridge._avoid_distance[:]=.2  # a newly invalid route cannot relax MPC comfort
    bridge._adapt_corridor_clearance()
    assert bridge._corridor_adjust['d_max']==.65
    bridge._manual_path=True
    bridge._adapt_corridor_clearance()
    assert bridge._corridor_adjust['d_max']==.65 and bridge._corridor_speed_cap==1.2


def test_external_path_clears_old_recovery_timers_history_and_preserves_cartesian_warm_start(bridge):
    warm = bridge.planner.cur_vel_array.copy()
    bridge.initial_path_callback(external_path())
    assert not bridge.arrived and not bridge.failed
    assert bridge._escape is None and bridge._recoveries == 0
    assert bridge._got_goal and bridge._manual_path
    assert bridge._stuck_since is bridge._stalled_since is bridge._stop_since is None
    assert not bridge._pose_history and not bridge._cmd_history
    np.testing.assert_array_equal(bridge.planner.cur_vel_array,warm)
    assert bridge.planner.cur_vel_array is not warm
    np.testing.assert_allclose(bridge.goal.ravel(),[5.,2.,.8])
    assert bridge.planner.resets == 1
    bridge._recover.assert_not_called()
    bridge._update_reference_path.assert_not_called()


def test_noncartesian_external_path_does_not_reuse_incompatible_warm_controls(bridge):
    bridge.planner = PlannerStub(cartesian=False)
    bridge.initial_path_callback(external_path())
    np.testing.assert_array_equal(bridge.planner.cur_vel_array,np.zeros((2,3)))


def test_new_normal_goal_also_clears_stale_history_and_returns_automatic_ownership(bridge):
    bridge._manual_path = True
    goal = np.array([[4.],[3.],[0.]])
    bridge.set_goal(goal)
    assert not bridge._manual_path and bridge._got_goal
    assert not bridge.failed and not bridge.arrived and bridge._escape is None
    assert bridge._stuck_since is bridge._stalled_since is bridge._stop_since is None
    assert not bridge._pose_history and not bridge._cmd_history
    np.testing.assert_array_equal(bridge.goal,goal)
    bridge._update_reference_path.assert_called_once_with(reason='new goal',force=True)


def test_manual_path_progress_monitor_does_not_take_over_even_with_stale_stall_state(bridge):
    bridge._manual_path = True
    bridge._check_progress(100.)
    bridge._recover.assert_not_called()
    assert bridge._stuck_since == 10. and bridge._stalled_since == 11.
    assert len(bridge._pose_history) == 2


def test_pause_cancel_clears_stalled_escape_and_history(bridge):
    bridge.cancel_callback(Empty())
    assert bridge.goal is None and bridge.arrived and not bridge.failed
    assert bridge._stuck_since is bridge._stalled_since is bridge._stop_since is None
    assert bridge._escape is None
    assert not bridge._pose_history and not bridge._cmd_history
    bridge._publish_stop.assert_called_once()


def prepare_external_control_cycle(node):
    node._manual_path = True
    node.arrived,node.failed,node._escape = False,False,None
    node.robot_state = np.zeros((3,1))
    node.goal = np.array([[5.],[0.],[0.]])
    node.goal_tolerance,node.max_linear = .35,2.
    node.startup_goal = None
    node.use_startup_waypoints = False
    node.global_planner = None
    node.use_local_planner = True
    node.obstacle_points = np.empty((3,0))
    node._cloud_stamp = 100.
    node._last_log = ClockTime()
    node.get_clock = Mock(return_value=SimpleNamespace(now=ClockTime))
    node._broadcast_robot_tf = Mock()
    node._publish_goal = Mock()
    node._due = Mock(return_value=False)
    node.cloud_rate,node.viz_rate = 12.,15.
    node.max_linear_accel,node.cmd_filter_tau = .8,.1
    node._adapt_speed = Mock()
    node._publish_action = Mock()
    node._publish_visualization = Mock()
    node._reference_blocked = Mock(return_value=True)
    node._maybe_dynamic_detour = Mock()


def test_external_reference_ending_far_from_goal_reports_failure_without_private_replan(bridge):
    prepare_external_control_cycle(bridge)
    bridge.planner.info = {'arrive':True,'stop':False}
    bridge._control_loop()
    assert bridge.failed and not bridge.arrived
    assert bridge._last_event == 'external route ended before reaching the goal'
    bridge._publish_stop.assert_called_once()
    bridge._update_reference_path.assert_not_called()
    bridge._recover.assert_not_called()
    bridge._publish_action.assert_not_called()


def test_local_block_monitor_does_not_replace_an_external_route(bridge):
    prepare_external_control_cycle(bridge)
    bridge._control_loop()
    assert not bridge.failed
    bridge._reference_blocked.assert_not_called()
    bridge._maybe_dynamic_detour.assert_not_called()
    bridge._update_reference_path.assert_not_called()
    bridge._publish_action.assert_called_once()


def test_external_safety_stop_never_runs_lateral_recovery(bridge,monkeypatch):
    prepare_external_control_cycle(bridge)
    bridge._stop_since = 98.
    bridge.planner.info = {'arrive':False,'stop':True}
    monkeypatch.setattr('neupan_ros2_bridge.time.time',lambda:100.)
    bridge._control_loop()
    bridge._publish_stop.assert_called_once()
    bridge._recover.assert_not_called()
    bridge._update_reference_path.assert_not_called()
    bridge._publish_action.assert_not_called()


def prepare_cached_live_route(node):
    from pathlib import Path as FilePath
    planner = GlobalPlanner(str(FilePath(__file__).parent/'map/big_arena.yaml'),
                            inflation_radius=.75,downsample_interval=.35)
    cloud = planner.expand_unknown_points(np.array([[0.],[0.],[.25]]),padding=.45)
    field = planner.fused_distance(cloud[:2].T)
    angles = np.linspace(-math.pi/2,math.pi/2,7)
    curve = [(1.4*math.cos(a),1.4*math.sin(a),0.) for a in angles]
    node.global_planner = planner
    node.robot_state = np.array(curve[0]).reshape(3,1)
    node.guidance_mode = False
    node._map_route = [curve[0],curve[-1]]
    node._avoid_route,node._avoid_distance = curve,field
    node.use_local_planner = True
    node.local_grid = object()
    node._local_plan = Mock()
    node.guide_window = 7.
    node._trim_window = lambda waypoints,window:waypoints
    return planner,field,curve


def test_cached_live_route_join_checks_fusion_before_skipping_bend_points(bridge):
    planner,field,curve = prepare_cached_live_route(bridge)
    assert planner.segment_free(curve[0][:2],curve[4][:2])
    assert not planner.segment_free(curve[0][:2],curve[4][:2],distance=field)
    waypoints,source = bridge._build_waypoints(np.asarray(curve[-1]).reshape(3,1))
    assert waypoints is not None and 'live local detour' in source
    points = [point[:2,0] for point in waypoints]
    assert all(planner.segment_free(a,b,distance=field) for a,b in zip(points[:-1],points[1:]))
    bridge._local_plan.assert_not_called()


def test_cached_live_route_with_no_safe_join_does_not_fallback_to_old_index(bridge):
    _,_,curve = prepare_cached_live_route(bridge)
    bridge.robot_state = np.zeros((3,1))  # inside the live keep-out field, free in PGM
    waypoints,source = bridge._build_waypoints(np.asarray(curve[-1]).reshape(3,1))
    assert waypoints is None
    assert 'no safe join' in source
    bridge._local_plan.assert_not_called()


def test_dynamic_blockage_detection_uses_padding_even_when_raw_cloud_is_clear(bridge,monkeypatch):
    planner,_,_ = prepare_cached_live_route(bridge)
    bridge._manual_path = False
    bridge._avoid_route = bridge._avoid_distance = None
    bridge.robot_state = np.array([[-.8],[-1.2],[0.]])
    bridge._map_route = [(-.8,-1.2,0.),(-.8,2.,0.),(-.8,5.,0.)]
    bridge.obstacle_points = np.array([[0.,0.,0.],[0.,0.,0.],[.2,.25,.3]])
    bridge.planner.initial_path = [np.array([[-.8],[y],[0.]]) for y in np.linspace(-1.2,2.,20)]
    bridge.planner.ipath = SimpleNamespace(point_index=0)
    bridge.ground_clearance,bridge.box_height,bridge.z_robot = .06,.5,.25
    bridge.get_parameter = Mock(return_value=SimpleNamespace(value=.45))
    bridge._dynamic_check_at,bridge._dynamic_blocked_since = 0.,None
    monkeypatch.setattr('neupan_ros2_bridge.time.monotonic',lambda:100.)
    bridge._maybe_dynamic_detour()
    # Raw points are .8m away from this reference, beyond the .70m trigger;
    # virtual padding puts it .35m away and must start the debounce timer.
    assert bridge._dynamic_blocked_since == 100.
    bridge._publish_stop.assert_not_called()


@pytest.mark.parametrize('reason,preserve',[('live blockage',False),('rolling window',True)])
def test_reference_handoff_only_preserves_warm_controls_for_rolling_window(bridge,reason,preserve):
    bridge.robot_state = np.zeros((3,1))
    bridge.goal = np.array([[5.],[0.],[0.]])
    bridge._manual_path = False
    bridge._frozen_route = None
    bridge._last_replan = 0.
    bridge.vis = False
    bridge._build_waypoints = Mock(return_value=(bridge.planner.initial_path,'global A*'))
    bridge._maybe_freeze_route = Mock()
    warm = bridge.planner.cur_vel_array.copy()
    assert NeuPANBridge._update_reference_path(bridge,reason=reason,force=True)
    expected = warm if preserve else np.zeros_like(warm)
    np.testing.assert_array_equal(bridge.planner.cur_vel_array,expected)
