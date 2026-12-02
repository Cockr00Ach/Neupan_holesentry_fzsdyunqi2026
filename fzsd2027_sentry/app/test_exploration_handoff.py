"""Exploration route continuity and bounded safe-space waiting, without ROS."""
import math
from unittest.mock import Mock

import numpy as np
import pytest

from autonomous_mapper import ExplorerConfig, ExplorationController, ExplorationPlan, FrontierPlanner


def room():
    data = np.full((120,220),-1,dtype=np.int16)
    data[10:110,10:170] = 0
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    return data


def status(plan, speed=.7):
    # Heading is deliberately unrelated to world travel (omnidirectional chassis).
    return {'mode':'driving','goal':[*plan.goal,0.], 'measured_speed':speed,
            'pose':[14.5,5.,math.pi/2]}


def setup_engine(gain=True, next_goal=(16.5,8.)):
    planner = FrontierPlanner()
    planner.update_map(room(),.1,(-.05,-.05))
    old = planner.plan_to_goal((12.,5.),(15.5,5.),2.)
    assert old is not None
    planner.select_frontier = Mock(return_value=old)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((12.,5.),{},0.)
    if gain:
        _,(y0,y1,x0,x1),unknown = engine.active_observation
        yy,xx = np.nonzero(unknown)
        data = planner.data.copy()
        data[y0+yy[:20],x0+xx[:20]] = 0
        planner.update_map(data,.1,planner.origin)
    candidate = planner.plan_to_goal((14.5,5.),next_goal,3.)
    assert candidate is not None
    planner.select_frontier = Mock(return_value=candidate)
    return engine,old,candidate


def advance(engine, old, now=1.25, speed=.7, pose=(14.5,5.)):
    engine.tick((pose[0]-.3,pose[1]),status(old,speed),now-.25)
    return engine.tick(pose,status(old,speed),now)


def test_productive_safe_forward_route_hands_off_while_moving_without_cancel():
    engine,old,candidate = setup_engine()
    action = advance(engine,old)
    assert action.path == candidate.path and not action.cancel
    assert action.parameters is None and not action.save
    assert engine.active is candidate and engine.handoffs == 1
    assert engine.last_information_gain >= engine.config.minimum_information_gain
    assert engine.reason == 'frontier_handoff'
    assert engine.status()['active_expected_gain'] == 3.
    assert engine.status()['active_route_length'] == round(candidate.length,3)
    assert old.goal in engine.planner.select_frontier.call_args.args[1]


@pytest.mark.parametrize('speed,now,pose',[
    (.20,1.25,(14.5,5.)),     # already too slow for a moving handoff
    (float('nan'),1.25,(14.5,5.)),
    (.7,.75,(14.5,5.)),      # must execute the active route for >= 1 s
    (.7,1.25,(14.2,5.)),     # more than 1.2 m of original safe route remains
])
def test_short_or_distant_execution_keeps_current_goal(speed,now,pose):
    engine,old,_ = setup_engine()
    action = advance(engine,old,now,speed,pose)
    assert action.path is None and not action.cancel
    assert engine.active is old and engine.handoffs == 0
    engine.planner.select_frontier.assert_not_called()


def test_no_actual_local_information_gain_does_not_skip_the_current_target():
    engine,old,_ = setup_engine(gain=False)
    action = advance(engine,old)
    assert action.path is None and engine.active is old and engine.handoffs == 0
    engine.planner.select_frontier.assert_not_called()


@pytest.mark.parametrize('next_goal',[(12.,5.),(15.7,5.)])
def test_reversing_or_nearby_replacement_preserves_current_goal(next_goal):
    engine,old,_ = setup_engine(next_goal=next_goal)
    action = advance(engine,old)
    assert action.path is None and not action.cancel
    assert engine.active is old and engine.handoffs == 0


def test_long_detour_to_nearly_the_same_goal_is_not_a_handoff():
    engine,old,_ = setup_engine()
    duplicate = ExplorationPlan((15.7,5.),[(14.5,5.),(14.5,6.),(15.7,6.),(15.7,5.)],3.,3.2,2)
    engine.planner.select_frontier.return_value = duplicate
    action = advance(engine,old)
    assert action.path is None and engine.active is old and engine.handoffs == 0


def test_new_obstacle_on_only_the_next_route_rejects_handoff_without_cancel():
    engine,old,_ = setup_engine()
    data = engine.planner.data.copy()
    data[65,155] = 100
    engine.planner.update_map(data,.1,engine.planner.origin)
    action = advance(engine,old)
    assert action.path is None and not action.cancel
    assert engine.active is old and engine.handoffs == 0


def test_blocked_current_route_cancels_instead_of_handing_off_through_it():
    engine,old,_ = setup_engine()
    engine.tick((14.2,5.),status(old),1.)
    data = engine.planner.data.copy()
    data[50,150] = 100
    engine.planner.update_map(data,.1,engine.planner.origin)
    action = engine.tick((14.5,5.),status(old),1.25)
    assert action.cancel and action.path is None
    assert engine.active is None and engine.pending_goal == old.goal and engine.handoffs == 0
    engine.planner.select_frontier.assert_not_called()


def test_failed_optional_handoff_search_is_limited_to_once_per_second():
    engine,old,_ = setup_engine()
    engine.planner.select_frontier.return_value = None
    advance(engine,old)
    assert engine.planner.select_frontier.call_count == 1
    engine.tick((14.7,5.),status(old),1.5)
    engine.tick((14.8,5.),status(old),2.)
    assert engine.planner.select_frontier.call_count == 1
    engine.tick((14.9,5.),status(old),2.25)
    assert engine.planner.select_frontier.call_count == 2
    assert engine.active is old and engine.handoffs == 0


def test_stale_other_goal_status_and_missing_actual_motion_cannot_trigger_handoff():
    engine,old,_ = setup_engine()
    engine._motion_pose = engine._motion_time = None
    engine.tick((14.5,5.),status(old),1.25)  # first odometry sample, no actual direction
    assert engine.active is old and engine.handoffs == 0
    stale = status(old)
    stale['goal'] = [1.,1.,0.]
    engine.tick((14.7,5.),stale,1.5)
    assert engine.active is old and engine.handoffs == 0
    engine.planner.select_frontier.assert_not_called()


def test_probe_never_uses_the_optional_moving_handoff():
    engine,old,_ = setup_engine()
    old.probe = True
    engine._observe_motion((14.2,5.),1.)
    engine._observe_motion((14.5,5.),1.25)
    assert engine._try_handoff((14.5,5.),status(old),1.25,1.) is None
    assert engine.active is old and engine.handoffs == 0
    engine.planner.select_frontier.assert_not_called()


def test_pause_and_reset_clear_motion_but_only_map_reset_clears_handoff_count():
    engine,old,_ = setup_engine()
    advance(engine,old)
    action = engine.control('pause',2.)
    assert action.cancel and engine._motion_direction is None and engine.handoffs == 1
    assert engine.tick((15.,5.),{},3.).path is None
    engine.reset_map(4.)
    assert engine.handoffs == 0 and engine.status()['active_expected_gain'] is None
    assert engine.status()['active_route_length'] is None


def unsafe_start():
    config = ExplorerConfig(safe_space_wait_timeout=3.)
    planner = FrontierPlanner(config)
    data = room()
    data[50,63] = 100
    planner.update_map(data,.1)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    return engine,data


def test_persistent_unsafe_start_fails_without_motion_probe_or_saving():
    engine,_ = unsafe_start()
    for now in (1.,2.,3.,3.9):
        action = engine.tick((6.,5.),{},now)
        assert action.path is None and not action.cancel and not action.save
        assert engine.mode == 'exploring' and engine.reason == 'waiting_for_safe_free_space'
    action = engine.tick((6.,5.),{},4.)
    assert engine.mode == 'failed' and engine.reason == 'safe_free_space_unavailable'
    assert action.cancel and action.path is None and not action.save and not engine.probe_used


def test_new_observations_can_restore_safe_space_before_the_wait_deadline():
    engine,data = unsafe_start()
    engine.tick((6.,5.),{},1.)
    data[50,63] = 0
    engine.planner.update_map(data,.1,engine.planner.origin)
    action = engine.tick((6.,5.),{},3.)
    assert action.path is not None and not action.cancel
    assert engine.mode == 'exploring' and engine._safe_space_wait_since is None
    assert engine.active is not None and not engine.active.probe


def test_faster_route_timer_does_not_accelerate_completion_confirmation_votes():
    planner = FrontierPlanner()
    planner.update_map(room(),.1)
    planner.last_reason = 'no_frontiers'
    planner.select_frontier = Mock(return_value=None)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    for now in (0.,.25,.5,.75,1.,1.25,1.5,1.75):
        action = engine.tick((6.,5.),{},now)
        assert engine.mode == 'exploring' and not action.save
    action = engine.tick((6.,5.),{},2.)
    assert engine.mode == 'complete' and action.cancel and action.save
