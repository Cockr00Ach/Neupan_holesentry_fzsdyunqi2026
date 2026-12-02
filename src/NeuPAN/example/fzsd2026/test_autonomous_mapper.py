"""Synthetic online-grid exploration tests; no ROS or simulator is started."""
import math

import numpy as np
import pytest
from shapely.geometry import LineString,box
from shapely.ops import unary_union

from autonomous_mapper import (ExplorerConfig,FrontierPlanner,ExplorationController,
                               route_position)


def observed_room():
    data = np.full((100,120),-1,dtype=np.int16)
    data[20:80,20:100] = 0
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    return data


def planner_for(data,config=None,origin=(0.,0.,0.)):
    planner = FrontierPlanner(config)
    planner.update_map(data,.1,origin)
    return planner


def assert_path_avoids_observed_obstacles(data,path,resolution=.1):
    rows,cols = np.nonzero(data >= 65)
    geometry = unary_union([box(x*resolution,y*resolution,(x+1)*resolution,(y+1)*resolution)
                            for y,x in zip(rows,cols)])
    line = LineString(path)
    assert not line.intersects(geometry)
    assert not line.buffer(math.hypot(.30,.25)).intersects(geometry)


def driving(plan):
    return {'goal':list(plan.goal)+[0.],'mode':'driving','measured_speed':.7}


def test_selects_interior_observed_reachable_frontier_with_clearance():
    data = observed_room()
    planner = planner_for(data)
    plan = planner.select_frontier((6.,5.))
    assert plan is not None
    cell = planner.world_to_cell(plan.goal)
    assert data[cell[1],cell[0]] == 0
    assert planner.known_clearance[cell[1],cell[0]] >= planner.config.frontier_standoff
    assert planner.clearance[cell[1],cell[0]] >= planner.config.goal_clearance
    assert math.dist((6.,5.),plan.goal) >= planner.config.min_goal_distance
    assert plan.information_gain > 0.
    assert_path_avoids_observed_obstacles(data,plan.path)


def test_frontier_route_goes_around_known_wall_without_cutting_inflation():
    data = np.zeros((100,120),dtype=np.int16)
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    data[20:75,59:62] = 100
    data[15:85,104:119] = -1
    planner = planner_for(data)
    plan = planner.select_frontier((3.,5.))
    assert plan is not None and plan.goal[0] > 8.
    assert plan.length > math.dist((3.,5.),plan.goal)+.5
    assert_path_avoids_observed_obstacles(data,plan.path)
    assert all(planner._line_clear(a,b) for a,b in zip(plan.path[:-1],plan.path[1:]))


def test_disconnected_free_island_and_unknown_shortcut_are_not_traversable():
    data = np.full((100,120),-1,dtype=np.int16)
    data[20:80,10:45] = 0
    data[20:80,65:110] = 0
    planner = planner_for(data)
    assert planner.plan_to_goal((2.,5.),(8.,5.)) is None
    plan = planner.select_frontier((2.,5.))
    assert plan is not None and plan.goal[0] < 4.5
    assert all(1. <= x < 4.5 for x,y in plan.path)


def test_frontiers_behind_closed_wall_are_not_selected():
    data = np.zeros((80,100),dtype=np.int16)
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    data[:,49:52] = 100
    data[10:70,85:99] = -1
    planner = planner_for(data)
    assert planner.select_frontier((2.5,4.)) is None
    assert planner.last_reason == 'no_reachable_interior_frontier'


def test_sparse_ray_gaps_do_not_destroy_frontier_and_occupied_cells_stay_blocked():
    data = observed_room()
    data[23:77,25:95:3] = -1
    data[42:48,68:72] = 100
    planner = planner_for(data)
    plan = planner.select_frontier((6.,5.))
    assert plan is not None
    assert np.any(planner.support & (data == -1))
    assert not np.any(planner.navigation & (data >= 65))
    assert_path_avoids_observed_obstacles(data,plan.path)


def test_sparse_sensor_fan_and_odom_blind_disk_bootstrap_without_prior_map():
    data = np.full((240,240),-1,dtype=np.int16)
    angles = np.linspace(0.,2*math.pi,80,endpoint=False)
    ranges = np.linspace(.3,5.,60)
    x = (120+np.cos(angles)[:,None]*ranges/.05).astype(int)
    y = (120+np.sin(angles)[:,None]*ranges/.05).astype(int)
    data[y,x] = 0
    assert data[120,120] == -1
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    plan = planner.select_frontier((6.,6.))
    assert plan is not None
    assert math.dist(plan.goal,(6.,6.)) >= planner.config.min_goal_distance
    assert planner.navigation[120,120]
    cell = planner.world_to_cell(plan.goal)
    assert data[cell[1],cell[0]] == 0


def test_small_observed_island_waits_for_clearance_without_false_completion():
    data = np.full((60,60),-1,dtype=np.int16)
    data[25:35,25:35] = 0
    engine = ExplorationController(planner_for(data))
    engine.control('start',0.)
    for now in range(6):
        action = engine.tick((3.,3.),{},float(now))
        assert action.path is None and not action.save
        assert engine.mode == 'exploring'
    assert engine.reason == 'waiting_for_frontier_clearance'


def test_goal_in_occupied_inflation_or_unknown_is_rejected():
    data = observed_room()
    data[40:45,70:75] = 100
    planner = planner_for(data)
    for goal in ((7.2,4.2),(7.6,4.2),(11.,5.)):
        assert planner.plan_to_goal((6.,5.),goal) is None


def test_map_origin_rotation_roundtrip_and_safe_path():
    origin = (-5.,2.,math.pi/2)
    planner = planner_for(observed_room(),origin=origin)
    cell = (60,50)
    xy = planner.cell_to_world(cell)
    assert planner.world_to_cell(xy) == cell
    plan = planner.select_frontier(xy)
    assert plan is not None
    goal_cell = planner.world_to_cell(plan.goal)
    assert planner.data[goal_cell[1],goal_cell[0]] == 0


def test_idle_pause_stop_and_manual_actions_do_not_reset_accumulated_map():
    planner = planner_for(observed_room())
    engine = ExplorationController(planner)
    assert engine.mode == 'idle'
    assert engine.tick((6.,5.),{},0.).path is None
    engine.control('start',0.)
    action = engine.tick((6.,5.),{},1.)
    assert action.path is not None
    known = engine.status()['known_area']
    paused = engine.control('pause',2.)
    assert paused.cancel and not paused.save and engine.mode == 'paused'
    assert engine.tick((6.,5.),{},10.).path is None
    assert engine.status()['known_area'] == known
    engine.control('start',11.)
    engine.tick((6.,5.),{},12.)
    manual = engine.control('manual',13.)
    assert not manual.cancel and not manual.save and engine.mode == 'paused'
    stopped = engine.control('stop',14.)
    assert stopped.cancel and stopped.save and engine.mode == 'idle'
    assert engine.status()['known_area'] == known


def test_same_route_survives_map_updates_and_duplicate_start_without_astar_churn():
    data = observed_room()
    planner = planner_for(data)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    active,searches = engine.active,planner.searches
    data[3,3] = 0  # a distant observation, outside the current connected route
    planner.update_map(data,.1)
    engine.control('start',2.)
    for now in range(2,9):
        action = engine.tick((6.,5.),driving(active),float(now))
        assert action.path is None and not action.cancel
    assert engine.active is active and planner.searches == searches


def test_timeout_blacklists_goal_and_selects_a_different_frontier():
    config = ExplorerConfig(goal_timeout=5.)
    engine = ExplorationController(planner_for(observed_room(),config))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    old = engine.active
    expired = engine.tick((6.,5.),driving(old),7.)
    assert expired.cancel and engine.active is None
    assert engine.blacklist and engine.reason == 'frontier_timeout_blacklisted'
    replacement = engine.tick((6.,5.),{},8.)
    assert replacement.path is not None
    assert math.dist(engine.active.goal,old.goal) > config.blacklist_radius


def test_matching_bridge_failure_reselects_but_stale_other_goal_failure_does_not():
    engine = ExplorationController(planner_for(observed_room()))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    goal = engine.active.goal
    stale = engine.tick((6.,5.),{'goal':[0.,0.,0.],'mode':'failed'},3.)
    assert not stale.cancel
    failed = engine.tick((6.,5.),{'goal':list(goal)+[0.],'mode':'failed'},4.)
    assert failed.cancel and engine.active is None and engine.blacklist


def test_new_real_obstacle_cancels_then_replans_once_without_crossing_it():
    data = observed_room()
    planner = planner_for(data)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    old = engine.active
    observation = engine.active_observation
    midpoint = (np.asarray(old.path[0])+np.asarray(old.path[-1]))*.5
    x,y = planner.world_to_cell(midpoint)
    data[y,x] = 100
    planner.update_map(data,.1)
    blocked = engine.tick((6.,5.),driving(old),2.)
    assert blocked.cancel and blocked.path is None and engine.pending_goal is not None
    replacement = engine.tick((6.,5.),{},3.)
    assert replacement.path is not None
    assert engine.active.goal == old.goal
    assert engine.active_observation is observation
    assert_path_avoids_observed_obstacles(data,replacement.path)


def test_insufficient_progress_replans_then_blacklists_after_bounded_attempts():
    config = ExplorerConfig(progress_timeout=2.,max_goal_replans=1)
    engine = ExplorationController(planner_for(observed_room(),config))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    stalled = engine.tick((6.,5.),driving(engine.active),4.)
    assert stalled.cancel and engine.reason == 'insufficient_progress_replanning'
    assert engine.tick((6.,5.),{},5.).path is not None
    abandoned = engine.tick((6.,5.),driving(engine.active),8.)
    assert abandoned.cancel and engine.blacklist


def test_progress_uses_arc_projection_on_long_straight_segment():
    path = [(0.,0.),(20.,0.)]
    _,remaining = route_position(path,(3.,0.))
    assert remaining == pytest.approx(17.)
    _,remaining = route_position(path,(4.,.2))
    assert remaining == pytest.approx(16.2)


def test_empty_map_waits_and_natural_completion_requests_save_only_once():
    planner = planner_for(np.full((60,80),-1,dtype=np.int16))
    engine = ExplorationController(planner)
    engine.control('start',0.)
    for now in range(10):
        assert not engine.tick((4.,3.),{},float(now)).save
        assert engine.mode == 'exploring'
    planner.update_map(np.zeros((60,80),dtype=np.int16),.1)
    actions = [engine.tick((4.,3.),{},float(now)) for now in range(10,13)]
    assert engine.mode == 'complete'
    assert sum(a.save for a in actions) == 1 and actions[-1].cancel
    assert not engine.tick((4.,3.),{},14.).save


def test_statistics_are_online_observations_and_unchanged_maps_are_cached():
    data = observed_room()
    planner = planner_for(data)
    assert planner.known_area == pytest.approx(np.count_nonzero(data >= 0)*.01)
    assert planner.known_fraction == pytest.approx(np.count_nonzero(data >= 0)/data.size)
    version = planner.version
    assert not planner.update_map(data.copy(),.1)
    assert planner.version == version


def test_online_map_reset_cancels_old_reference_before_waiting_for_observations():
    data = observed_room()
    planner = planner_for(data)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    assert engine.active is not None
    planner.update_map(np.full_like(data,-1),.1)
    action = engine.tick((6.,5.),{},2.)
    assert action.cancel and engine.active is None
    assert engine.mode == 'exploring' and engine.reason == 'waiting_for_initial_observations'


def test_astar_budget_exhaustion_retries_then_fails_without_claiming_completion():
    config = ExplorerConfig(max_expansions=2, max_failures=5)
    # A real detour is required. A clear direct connection correctly avoids A*
    # and therefore cannot be used to force its search-budget failure.
    data = np.zeros((100,120),dtype=np.int16)
    data[[0,-1],:] = 100
    data[:,[0,-1]] = 100
    data[20:75,59:62] = 100
    data[15:85,104:119] = -1
    planner = planner_for(data, config)
    engine = ExplorationController(planner)
    engine.control('start', 0.)
    for now in range(1, 5):
        action = engine.tick((3., 5.), {}, float(now))
        assert engine.mode == 'exploring'
        assert engine.reason == 'search_budget_exhausted'
        assert not action.path and not action.save
    action = engine.tick((3., 5.), {}, 5.)
    assert engine.mode == 'failed' and engine.reason == 'frontier_search_budget_exhausted'
    assert action.cancel and not action.save

    # The map does have accessible frontiers; increasing only the budget proves
    # the earlier failures were not evidence that exploration had exhausted it.
    normal = planner_for(data)
    assert normal.select_frontier((3., 5.)) is not None


def reveal_unknown_cells(planner, snapshot, cells=12):
    _,bounds,unknown = snapshot
    y0,y1,x0,x1 = bounds
    yy,xx = np.nonzero(unknown)
    assert len(yy) >= cells
    data = planner.data.copy()
    data[y0+yy[:cells], x0+xx[:cells]] = 0
    planner.update_map(data, planner.resolution, planner.origin)


def test_successful_frontier_without_new_observations_is_cooled_and_changes_region():
    config = ExplorerConfig(observation_wait=0., blacklist_duration=600.)
    engine = ExplorationController(planner_for(observed_room(), config))
    engine.control('start', 0.)
    pose,goals = (6.,5.),[]
    known = engine.planner.known_area
    now = 0.
    for _ in range(40):
        now += 1.
        action = engine.tick(pose, {}, now)
        if action.path is None:
            break
        goal = engine.active.goal
        assert all(math.dist(goal,old) > config.blacklist_radius*.99 for old in goals)
        goals.append(goal)
        pose = goal
        now += 1.
        engine.tick(pose, {'goal':list(goal)+[0.], 'mode':'arrived', 'measured_speed':0.}, now)
        assert engine.active is None
        assert engine.reason == 'frontier_reached_without_information_gain'
    assert len(goals) > 4 and engine.planner.known_area == known
    assert engine.reason == 'waiting_for_new_frontier_observations'
    assert engine.mode == 'exploring'
    action = engine.tick(pose, {}, now+config.progress_timeout+1.)
    assert engine.mode == 'failed' and engine.reason == 'frontiers_without_information_gain'
    assert action.cancel and not action.save


def test_real_local_observation_gain_finishes_without_an_extra_arrival_wait():
    engine = ExplorationController(planner_for(observed_room()))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    goal = engine.active.goal
    reveal_unknown_cells(engine.planner, engine.active_observation)
    action = engine.tick(goal, {'goal':list(goal)+[0.], 'mode':'arrived', 'measured_speed':0.}, 1.1)
    assert engine.active is not None and engine.active.goal != goal
    assert action.path == engine.active.path and not action.cancel
    assert engine.reason == 'following_frontier_route' and not engine.no_information_goals
    assert engine.last_information_gain >= engine.config.minimum_information_gain


def test_uninformative_arrival_waits_for_a_late_map_before_cooling():
    engine = ExplorationController(planner_for(observed_room()))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    goal = engine.active.goal
    status = {'goal':list(goal)+[0.], 'mode':'arrived', 'measured_speed':0.}
    engine.tick(goal,status,2.)
    assert engine.active is not None and engine.reason == 'waiting_for_frontier_observation'
    assert not engine.no_information_goals
    reveal_unknown_cells(engine.planner,engine.active_observation)
    action = engine.tick(goal,status,2.5)
    assert engine.active is not None and engine.active.goal != goal
    assert action.path == engine.active.path and engine.reason == 'following_frontier_route'
    assert not engine.no_information_goals


def test_uninformative_goal_cooldown_requires_local_gain_not_a_distant_map_update():
    config = ExplorerConfig(observation_wait=0.)
    engine = ExplorationController(planner_for(observed_room(),config))
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    goal = engine.active.goal
    engine.tick(goal,{'goal':list(goal)+[0.], 'mode':'arrived', 'measured_speed':0.},2.)
    old = engine.no_information_goals[0]
    data = engine.planner.data.copy()
    data[3,3] = 0
    engine.planner.update_map(data,.1)
    engine.tick(goal,{},3.)
    assert any(item[2] is old[2] for item in engine.no_information_goals)
    reveal_unknown_cells(engine.planner,old[2])
    engine.tick(goal,driving(engine.active),4.)
    assert not any(item[2] is old[2] for item in engine.no_information_goals)


def test_reobserving_a_noisy_known_cell_is_not_new_information():
    planner = planner_for(observed_room())
    data = planner.data.copy()
    data[75,60] = -1
    planner.update_map(data,.1)
    snapshot = planner.observation_snapshot((6.,7.55))
    data[75,60] = 0
    planner.update_map(data,.1)
    assert planner.observation_gain(snapshot) == 0.
    reveal_unknown_cells(planner,snapshot)
    assert planner.observation_gain(snapshot) >= planner.config.minimum_information_gain


def nearfield_ring(obstacles=True):
    data = np.full((240,240),-1,dtype=np.int16)
    yy,xx = np.indices(data.shape)
    ranges = np.hypot((xx+.5)*.05-6.,(yy+.5)*.05-6.)
    data[(ranges>=1.03)&(ranges<4.)] = 0
    data[ranges<.20] = 0  # actual inscribed chassis footprint, not the blind ring
    if obstacles:
        data[[0,-1],:] = 100
        data[:,[0,-1]] = 100
    return data,ranges


def probe_ack(goal=None,mode='idle',speed=0.):
    return {'goal':None if goal is None else list(goal)+[0.], 'mode':mode,
            'measured_speed':speed, 'ref_speed':.30, 'ref_speed_default':1.,
            'live':{'max_linear':.30,'min_ref_speed':.10}}


@pytest.mark.parametrize('one_obstacle',[False,True])
def test_unknown_or_obstacle_only_map_never_claims_exploration_finished(one_obstacle):
    data = np.full((240,240),-1,dtype=np.int16)
    if one_obstacle:
        data[120,200] = 100
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    for now in range(1,12):
        action = engine.tick((6.,6.),{},float(now))
        assert engine.mode == 'exploring'
        assert not action.save and action.path is None and action.parameters is None


def test_ground_ring_probe_is_bounded_real_ground_and_requires_speed_ack_before_motion():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    original = planner.data.copy()
    action = engine.tick((6.,6.),{},1.)
    assert action.path is None and action.cancel
    assert action.parameters == {'ref_speed':.3,'max_linear':.3,'min_ref_speed':.1}
    assert engine.active.probe and engine.probe_stage == 'arming'
    plan = engine.active
    assert 1. <= plan.length <= 1.3
    cell = planner.world_to_cell(plan.goal)
    assert data[cell[1],cell[0]] == 0
    # This path intentionally contains an unknown interval; the map is untouched.
    assert not planner.path_is_clear(plan.path,(6.,6.))
    assert planner.probe_path_is_clear(plan.path,(6.,6.))
    np.testing.assert_array_equal(planner.data,original)
    assert engine.tick((6.,6.),{'ref_speed':.3,'measured_speed':0.},2.).path is None
    moving = engine.tick((6.,6.),probe_ack(),3.)
    assert moving.path == plan.path and engine.probe_stage == 'moving'


def test_known_obstacle_ring_blocks_probe_and_waits_without_completion():
    data,ranges = nearfield_ring()
    data[(ranges>=.80)&(ranges<=.90)] = 100
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    for now in range(1,8):
        action = engine.tick((6.,6.),{},float(now))
        assert action.path is None and action.parameters is None
        assert engine.mode == 'exploring' and not action.save


def test_probe_rejects_isolated_ground_pixels_without_neighbour_support():
    data,_ = nearfield_ring()
    data[data==0] = -1
    data[120,142] = 0
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    assert planner.select_probe((6.,6.)) is None


def test_probe_completion_restores_normal_mapping_parameters_then_normal_route():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    goal = engine.active.goal
    engine.tick((6.,6.),probe_ack(),2.)
    completed = engine.tick(goal,probe_ack(goal,'arrived'),5.)
    assert completed.cancel and completed.restore_speed
    assert completed.parameters == {'ref_speed':1.,'max_linear':1.,'min_ref_speed':.6}
    assert engine.active is None and engine.probe_used
    normal = engine.tick(goal,probe_ack(goal,'arrived'),6.)
    assert normal.path is not None and not engine.active.probe
    assert normal.parameters is None  # the higher speed was restored while stopped


def test_probe_unknown_interval_is_not_cancelled_but_new_real_obstacle_is():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    goal = engine.active.goal
    engine.tick((6.,6.),probe_ack(),2.)
    direction = (np.asarray(goal)-np.asarray((6.,6.))) / math.dist(goal,(6.,6.))
    halfway = np.asarray((6.,6.))+.25*direction
    action = engine.tick(halfway,probe_ack(goal,'driving',.25),3.)
    assert not action.cancel and engine.active is not None
    x,y = planner.world_to_cell(np.asarray((6.,6.))+.65*direction)
    data[y,x] = 100
    planner.update_map(data,.05)
    stopped = engine.tick(halfway,probe_ack(goal,'driving',.25),3.5)
    assert stopped.cancel and stopped.restore_speed and engine.active is None


def test_unacknowledged_probe_never_starts_and_does_not_repeat_blind_motion():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    stopped = engine.tick((6.,6.),{},5.)
    assert stopped.cancel and stopped.restore_speed and engine.active is None
    for now in range(6,12):
        action = engine.tick((6.,6.),{},float(now))
        assert action.path is None and action.parameters is None
        assert engine.mode == 'exploring'


def test_reset_cancels_and_forgets_old_observations_even_if_next_map_is_nonempty():
    planner = planner_for(observed_room())
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,5.),{},1.)
    engine.no_information_goals.append(((6.,5.),100.,engine.active_observation))
    action = engine.reset_map(2.)
    assert action.cancel and engine.mode == 'exploring'
    assert planner.data is planner.observed is None
    assert engine.active is None and not engine.no_information_goals and not engine.blacklist
    replacement = np.full_like(observed_room(),-1)
    replacement[3,3] = 0
    planner.update_map(replacement,.1)
    assert planner.observed[3,3] and not planner.observed[50,60]
    assert not engine.tick((6.,5.),{},3.).save


@pytest.mark.parametrize('mode',['idle','paused'])
def test_map_reset_preserves_idle_or_paused_state(mode):
    engine = ExplorationController(planner_for(observed_room()))
    engine.mode = mode
    assert engine.reset_map(1.).cancel
    assert engine.mode == mode


def test_natural_completion_requires_consecutive_confirmations():
    planner = planner_for(np.zeros((60,80),dtype=np.int16))
    engine = ExplorationController(planner)
    reasons = iter(['no_frontiers','waiting_for_safe_free_space','no_frontiers','no_frontiers','no_frontiers'])
    def select(*args):
        planner.last_reason = next(reasons)
        return None
    planner.select_frontier = select
    engine.control('start',0.)
    for now in range(1,5):
        assert not engine.tick((4.,3.),{},float(now)).save
        assert engine.mode == 'exploring'
    assert engine.tick((4.,3.),{},5.).save and engine.mode == 'complete'


def test_probe_speed_cap_request_is_retried_without_publishing_motion():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    initial = engine.tick((6.,6.),{},1.)
    retried = engine.tick((6.,6.),{},2.)
    assert retried.cancel and retried.path is None
    assert retried.parameters == initial.parameters
    assert engine.probe_stage == 'arming'


def test_probe_path_rejects_excess_distance_and_out_of_map_target():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    assert not planner.probe_path_is_clear([(6.,6.),(7.4,6.)],(6.,6.))
    assert not planner.probe_path_is_clear([(11.2,6.),(12.2,6.)],(11.2,6.))


@pytest.mark.parametrize('failure',['timeout','distance_budget'])
def test_probe_stops_on_time_or_total_motion_budget_and_restores_speed(failure):
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    goal = engine.active.goal
    engine.tick((6.,6.),probe_ack(),2.)
    if failure == 'timeout':
        stopped = engine.tick((6.,6.),probe_ack(goal,'driving'),13.)
    else:
        direction = (np.asarray(goal)-np.asarray((6.,6.))) / math.dist(goal,(6.,6.))
        action = engine.tick(np.asarray((6.,6.))+.9*direction,
                             probe_ack(goal,'driving',.25),3.)
        assert not action.cancel
        stopped = engine.tick((6.,6.),probe_ack(goal,'driving',.25),4.)
    assert stopped.cancel and stopped.restore_speed and engine.active is None
    assert stopped.parameters['max_linear'] == 1.


def test_probe_pause_restores_speed_and_only_a_map_reset_can_rearm_it():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    engine.tick((6.,6.),probe_ack(),2.)
    paused = engine.control('pause',2.5)
    assert paused.parameters['max_linear'] == 1. and paused.restore_speed
    engine.control('start',3.)
    assert engine.probe_used
    assert engine.tick((6.,6.),{},4.).parameters is None
    reset = engine.reset_map(5.)
    assert reset.cancel and not engine.probe_used
    planner.update_map(data,.05)
    assert engine.tick((6.,6.),{},6.).parameters['max_linear'] == .3


def test_map_reset_during_an_active_probe_cancels_and_restores_normal_limits():
    data,_ = nearfield_ring()
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    engine.tick((6.,6.),probe_ack(),2.)
    reset = engine.reset_map(3.)
    assert reset.cancel and reset.restore_speed
    assert reset.parameters == {'ref_speed':1.,'max_linear':1.,'min_ref_speed':.6}
    assert engine.active is None and engine.mode == 'exploring'
    assert planner.data is planner.observed is None


def test_probe_accepts_continuous_thin_ground_rings_without_a_filled_annulus():
    data,ranges = nearfield_ring()
    data[(data==0)&(ranges>=.20)] = -1
    data[(np.abs(ranges-1.06)<.025)|(np.abs(ranges-1.21)<.025)] = 0
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    planner._prepare((6.,6.))
    from scipy import ndimage
    from autonomous_mapper import disk
    kernel = disk(3)
    fraction = ndimage.convolve(planner.free.astype(float),kernel/kernel.sum(),mode='constant')
    targets = planner.free&(ranges>=1.)&(ranges<=1.3)
    # The former .65 requirement rejects every real thin-ring target.
    assert np.max(fraction[targets]) < .65
    plan = planner.select_probe((6.,6.))
    assert plan is not None and plan.probe and 1. <= plan.length <= 1.3
    x,y = planner.world_to_cell(plan.goal)
    assert data[y,x] == 0
    assert planner.probe_path_is_clear(plan.path,(6.,6.))


def test_probe_rejects_six_pixel_compact_cluster_without_spatial_support():
    data,_ = nearfield_ring()
    data[data==0] = -1
    data[119:121,141:144] = 0
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    assert planner.select_probe((6.,6.)) is None


def test_probe_rejects_disconnected_free_speckles_even_with_enough_neighbours():
    data,_ = nearfield_ring()
    data[data==0] = -1
    for dy,dx in [(0,0),(0,-3),(0,3),(-3,0),(3,0),(-2,-2),(2,2)]:
        data[120+dy,142+dx] = 0
    planner = FrontierPlanner()
    planner.update_map(data,.05)
    assert planner.select_probe((6.,6.)) is None


def stalled_probe_engine(wait_timeout=3.):
    data,ranges = nearfield_ring()
    planner = FrontierPlanner(ExplorerConfig(nearfield_wait_timeout=wait_timeout))
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    goal = engine.active.goal
    engine.tick((6.,6.),probe_ack(),2.)
    stopped = engine.tick((6.,6.),probe_ack(goal,'driving'),7.)
    assert stopped.cancel and stopped.restore_speed and engine.active is None
    return engine,data,ranges


def test_stalled_probe_wait_ends_in_explicit_failure_without_more_motion_or_save():
    engine,_,_ = stalled_probe_engine()
    for now in (8.,9.):
        action = engine.tick((6.,6.),probe_ack(),now)
        assert engine.mode == 'exploring' and engine.reason == 'waiting_for_nearfield_observations'
        assert action.path is None and action.parameters is None and not action.save
    stopped = engine.tick((6.,6.),probe_ack(),10.)
    assert stopped.cancel and not stopped.save and stopped.path is None
    assert engine.mode == 'failed' and engine.reason == 'probe_failed_nearfield'
    assert engine.goals_sent == 1


def test_unrelated_fresh_map_updates_do_not_extend_failed_probe_connection_wait():
    engine,data,_ = stalled_probe_engine()
    for index,now in enumerate((8.,9.,10.)):
        data[3+index,3] = 0
        assert engine.planner.update_map(data,.05)
        action = engine.tick((6.,6.),probe_ack(),now)
        assert action.path is None and not action.save
    assert engine.mode == 'failed' and engine.reason == 'probe_failed_nearfield'
    assert action.cancel and engine.goals_sent == 1


def test_actual_new_free_connection_resumes_normal_route_before_wait_deadline():
    engine,data,ranges = stalled_probe_engine()
    assert engine.tick((6.,6.),probe_ack(),8.).path is None
    data[ranges<4.] = 0  # a new measured-free connection, not a metadata/version change
    engine.planner.update_map(data,.05)
    normal = engine.tick((6.,6.),probe_ack(),9.)
    assert normal.path is not None and not engine.active.probe
    assert engine.mode == 'exploring' and engine._nearfield_wait_since is None
    engine.tick((6.,6.),driving(engine.active),11.)
    assert engine.mode == 'exploring'


def test_pause_excludes_paused_time_from_connection_wait_without_rearming_probe():
    engine,_,_ = stalled_probe_engine()
    engine.tick((6.,6.),probe_ack(),8.)
    engine.control('pause',9.)
    assert engine.tick((6.,6.),probe_ack(),100.).path is None
    engine.control('start',100.)
    for now in (101.,103.):
        action = engine.tick((6.,6.),probe_ack(),now)
        assert engine.mode == 'exploring' and action.path is None and action.parameters is None
    assert engine.tick((6.,6.),probe_ack(),104.).cancel
    assert engine.mode == 'failed' and engine.probe_used and engine.goals_sent == 1


def test_explicit_map_reset_clears_failed_probe_connection_wait():
    engine,data,_ = stalled_probe_engine()
    engine.tick((6.,6.),probe_ack(),8.)
    engine.reset_map(9.)
    assert engine._nearfield_wait_since is None and not engine.probe_used
    engine.planner.update_map(data,.05)
    arming = engine.tick((6.,6.),{},100.)
    assert engine.mode == 'exploring' and engine.active.probe
    assert arming.parameters['max_linear'] == .3


def test_completed_probe_also_fails_if_its_ground_patch_never_connects_to_a_normal_route():
    data,ranges = nearfield_ring()
    data[data==0] = -1
    data[ranges<.20] = 0
    yy,xx = np.indices(data.shape)
    patch = np.hypot((xx+.5)*.05-7.15,(yy+.5)*.05-6.)<.16
    data[patch] = 0
    planner = FrontierPlanner(ExplorerConfig(nearfield_wait_timeout=3.))
    planner.update_map(data,.05)
    engine = ExplorationController(planner)
    engine.control('start',0.)
    engine.tick((6.,6.),{},1.)
    goal = engine.active.goal
    engine.tick((6.,6.),probe_ack(),2.)
    completed = engine.tick(goal,probe_ack(goal,'arrived'),4.)
    assert completed.cancel and completed.restore_speed
    assert engine.active is None and engine.probe_used
    for now in (5.,6.):
        assert engine.tick(goal,probe_ack(),now).path is None
        assert engine.mode == 'exploring'
    failed = engine.tick(goal,probe_ack(),7.)
    assert failed.cancel and not failed.save and engine.reason == 'probe_failed_nearfield'
