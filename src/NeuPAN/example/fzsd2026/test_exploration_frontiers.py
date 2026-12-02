"""Information-driven online frontier choice; no ROS, PGM or simulator input."""
import math

import numpy as np
import pytest

from autonomous_mapper import FrontierPlanner


def planner_for(data):
    planner = FrontierPlanner()
    planner.update_map(data,.1)
    return planner


def bordered(shape=(200,300)):
    data = np.zeros(shape,dtype=np.int16)
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    return data


def test_far_large_unknown_region_beats_nearby_fragmented_holes():
    data = bordered()
    for x,y in [(8.,9.),(8.,10.8),(6.3,11.8),(5.3,9.)]:
        data[int(y*10):int((y+1)*10),int(x*10):int((x+1)*10)] = -1
    data[50:150,130:260] = -1
    planner = planner_for(data)
    plan = planner.select_frontier((7.,10.))
    assert plan is not None
    assert plan.goal[0] > 11.
    assert 3. <= plan.length <= 6.5
    assert plan.information_gain > 10.
    x,y = planner.world_to_cell(plan.goal)
    assert data[y,x] == 0
    assert all(planner._line_clear(a,b) for a,b in zip(plan.path[:-1],plan.path[1:]))


def test_visible_unknown_gain_does_not_count_area_behind_known_wall():
    data = bordered()
    data[:,100:103] = 100
    data[65:135,110:145] = -1
    planner = planner_for(data)
    planner._prepare((8.,10.))
    unknown = data < 0
    assert planner._visible_unknown_gain((8.,10.),unknown) == 0.
    data[:,100:103] = 0
    planner.update_map(data,.1)
    planner._prepare((8.,10.))
    assert planner._visible_unknown_gain((8.,10.),unknown) > 1.


def test_frontier_search_budget_represents_several_directions_instead_of_one_hole():
    data = np.full((100,120),-1,dtype=np.int16)
    data[20:80,20:100] = 0
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    planner = planner_for(data)
    original = planner.plan_to_goal
    evaluated = []
    def record(robot,goal,gain=0.):
        evaluated.append(goal)
        return original(robot,goal,gain)
    planner.plan_to_goal = record
    assert planner.select_frontier((6.,5.)) is not None
    quadrants = {int((math.atan2(y-5.,x-6.)%(2.*math.pi))*4/(2.*math.pi))
                 for x,y in evaluated}
    assert quadrants == {0,1,2,3}
    assert len(evaluated) <= planner.config.candidate_count


def test_close_frontier_fallback_remains_available_in_a_small_observed_region():
    data = np.full((80,80),-1,dtype=np.int16)
    data[25:55,25:55] = 0
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    plan = planner_for(data).select_frontier((4.,4.))
    assert plan is not None and 1. <= plan.length < 3.


def test_large_unknown_reward_cannot_pull_a_path_through_a_narrow_door():
    data = bordered()
    data[:,100:103] = 100
    data[98:102,100:103] = 0  # 0.4 m opening, narrower than the inflated robot
    data[1:-1,140:-1] = -1
    planner = planner_for(data)
    assert planner.select_frontier((6.,10.)) is None
    assert planner.last_reason == 'no_reachable_interior_frontier'


def test_unknown_gap_cannot_be_used_as_a_shortcut_to_a_separate_free_island():
    data = np.full((100,140),-1,dtype=np.int16)
    data[20:80,10:45] = 0
    data[10:90,70:130] = 0
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    planner = planner_for(data)
    assert planner.plan_to_goal((2.,5.),(9.,5.)) is None
    plan = planner.select_frontier((2.,5.))
    assert plan is not None and plan.goal[0] < 4.5
    assert all(1. <= x < 4.5 for x,y in plan.path)


@pytest.mark.parametrize('start,goal',[
    ((12.,5.),(15.5,5.)),((15.5,5.),(12.,5.)),
    ((5.,12.),(5.,15.5)),((5.,15.5),(5.,12.)),
])
def test_exact_grid_boundary_endpoint_does_not_overshoot_the_segment(start,goal):
    planner = planner_for(bordered())
    plan = planner.plan_to_goal(start,goal)
    assert plan is not None and plan.goal == goal
    assert plan.path[-1] == goal
    assert all(planner._line_clear(a,b) for a,b in zip(plan.path[:-1],plan.path[1:]))


def test_dda_still_rejects_an_interior_corner_squeeze():
    planner = planner_for(bordered())
    planner._prepare((2.05,2.05))
    mask = planner.navigation.copy()
    mask[20,21] = False
    assert not planner._line_clear((2.05,2.05),(2.25,2.25),mask=mask)


def test_closed_endpoint_touching_a_blocked_corner_is_rejected_without_advancing_past_it():
    planner = planner_for(bordered())
    planner._prepare((15.45,5.05))
    mask = planner.navigation.copy()
    mask[49,154] = False
    assert not planner._line_clear((15.45,5.05),(15.5,5.0),mask=mask)
