"""No ROS: verify cleanup proposals preserve map evidence and real safe routes."""
import numpy as np
from PIL import Image
import yaml

from autonomous_mapper import FrontierPlanner
from global_planner import GlobalPlanner
from exploration_cleanup import (CleanupConfig,ViewOutcome,cleanup_budget_reason,
    cleanup_viewpoints,select_verified_dock,visible_unknown_cells)


def planner_for(data):
    planner=FrontierPlanner()
    planner.update_map(data,.1,(0.,0.))
    return planner


def room():
    data=np.zeros((160,180),dtype=np.int16)
    data[[0,-1],:]=100;data[:,[0,-1]]=100
    return data


def test_already_strict_safe_pose_needs_no_relocation_but_has_real_visited_test_goal():
    data=room();planner=planner_for(data)
    result=select_verified_dock(planner,(8.,8.),[(8.,8.),(11.,8.),(12.,8.)])
    assert result is not None and result.already_suitable
    assert result.dock_plan is None and result.dock==(8.,8.)
    assert result.navigation_target in ((11.,8.),(12.,8.))
    assert len(result.strict_navigation_path)>=2 and result.actual_clearance>=.75
    np.testing.assert_array_equal(planner.data,data)


def test_bad_current_pose_moves_to_observed_free_dock_with_arrival_margin(tmp_path):
    data=room();data[50,50]=-1
    planner=planner_for(data)
    original=planner.data.copy()
    result=select_verified_dock(planner,(5.35,5.05),[(6.,7.),(9.,7.),(10.,7.)])
    assert result is not None and not result.already_suitable
    assert result.dock_plan is not None
    assert result.actual_clearance>=1.15
    assert result.minimum_clearance_at_035_arrival>=.75
    assert planner.path_is_clear(result.dock_plan.path,(5.35,5.05))
    assert result.navigation_target in ((6.,7.),(9.,7.),(10.,7.))
    pixels=np.full(data.shape,205,dtype=np.uint8)
    pixels[data==0]=254;pixels[data==100]=0
    Image.fromarray(pixels[::-1]).save(tmp_path/'map.pgm')
    (tmp_path/'map.yaml').write_text(yaml.safe_dump({'image':'map.pgm',
        'resolution':.1,'origin':[0.,0.,0.],'negate':0,
        'occupied_thresh':.65,'free_thresh':.196}))
    actual_saved=GlobalPlanner(str(tmp_path/'map.yaml'),.75)
    assert actual_saved.plan(result.dock,result.navigation_target) is not None
    for angle in np.linspace(0,2*np.pi,32,endpoint=False):
        arrival=np.asarray(result.dock)+.35*np.array([np.cos(angle),np.sin(angle)])
        assert actual_saved.is_free(arrival)
    np.testing.assert_array_equal(planner.data,original)


def test_unknown_or_missing_real_visited_targets_never_produces_fake_dock():
    assert select_verified_dock(planner_for(np.full((160,180),-1)),(5.,5.),[(8.,5.)]) is None
    assert select_verified_dock(planner_for(room()),(5.,5.),[]) is None


def test_unreachable_safe_room_cannot_be_used_as_a_dock():
    data=room();data[:,90]=100
    assert select_verified_dock(planner_for(data),(4.,7.),[(12.,7.),(15.,7.)]) is None


def test_observation_gain_excludes_the_ground_blind_ring_and_wall_shadow():
    occupied=np.zeros((100,120),dtype=bool);targets=np.zeros_like(occupied)
    targets[49:52,49:52]=True
    assert not visible_unknown_cells(occupied,targets,.1,(0.,0.),(5.05,5.05))
    assert visible_unknown_cells(occupied,targets,.1,(0.,0.),(3.55,5.05))
    occupied[:,42]=True
    assert not visible_unknown_cells(occupied,targets,.1,(0.,0.),(3.55,5.05))


def test_cleanup_proposes_different_observed_viewpoints_without_painting_holes():
    data=room();data[78:81:2,78:81:2]=-1
    original=data.copy()
    views=cleanup_viewpoints(data,.1,(0.,0.),(8.55,8.55),focus_xy=(8.,8.))
    assert views
    for view in views:
        x,y=np.floor(np.asarray(view.goal)/.1).astype(int)
        assert data[y,x]==0 and view.expected_area>=.025
        assert .8<=view.approximate_travel<=4.5
    np.testing.assert_array_equal(data,original)


def test_cleanup_has_finite_actual_gain_and_travel_budgets():
    no_gain=[ViewOutcome((1.,1.),0.,1.)]*3
    assert cleanup_budget_reason(no_gain,5.)=='cleanup_without_observation_gain'
    assert cleanup_budget_reason([ViewOutcome((1.,1.),.1,100.)],5.)=='cleanup_distance_budget_exhausted'
    assert cleanup_budget_reason([],180.)=='cleanup_time_budget_exhausted'
    assert cleanup_budget_reason([ViewOutcome((1.,1.),.1,1.)]*24,5.)=='cleanup_view_budget_exhausted'
    assert cleanup_budget_reason([ViewOutcome((1.,1.),.1,1.)],5.) is None
