"""Batch shortest paths retain A* costs, connectivity and safety validation."""
import math
from unittest.mock import Mock

import numpy as np
import pytest

from autonomous_mapper import ExplorerConfig, FrontierPlanner


def prepared(data, start, config=None):
    planner = FrontierPlanner(config)
    planner.update_map(data,.1)
    assert planner._prepare(start)
    return planner


def route_cost(planner, cells):
    return sum(math.dist(a,b)*(1.+.5*max(0.,.9-planner.clearance[b[1],b[0]])**2)
               for a,b in zip(cells[:-1],cells[1:]))


def large_frontier(config=None):
    data = np.zeros((200,220),dtype=np.int16)
    data[[0,-1],:] = 100
    data[:,0] = 100
    data[:,200:] = -1
    data[30:170,98:102] = 100
    return prepared(data,(3.05,10.05),config)


def test_single_source_cost_matches_original_astar_for_multiple_detours():
    planner = large_frontier()
    start = planner.world_to_cell((3.05,10.05))
    planner._routing_batch = planner._new_routing_batch((3.05,10.05),8)
    assert planner._routing_batch is not None
    for xy in ((18.05,4.05),(18.05,10.05),(18.05,15.05),(2.05,17.05)):
        goal = planner.world_to_cell(xy)
        batch = planner._batch_route_cells(start,goal)
        reference = planner._astar(start,goal)
        assert batch[0] == reference[0] == start
        assert batch[-1] == reference[-1] == goal
        assert route_cost(planner,batch) == pytest.approx(route_cost(planner,reference),abs=1e-8)
        assert all(planner.navigation[y,x] for x,y in batch)
        for a,b in zip(batch[:-1],batch[1:]):
            if a[0]!=b[0] and a[1]!=b[1]:
                assert planner.navigation[a[1],b[0]] and planner.navigation[b[1],a[0]]


def test_selection_builds_one_tree_and_releases_it_after_all_candidates():
    planner = large_frontier()
    planner._build_routing_tree = Mock(wraps=planner._build_routing_tree)
    planner._astar = Mock(side_effect=AssertionError('large batch reran A*'))
    plan = planner.select_frontier((3.05,10.05))
    assert plan is not None
    assert planner._build_routing_tree.call_count == 1
    assert planner._routing_batch is None
    assert all(planner._line_clear(a,b) for a,b in zip(plan.path[:-1],plan.path[1:]))


def test_batch_state_is_released_if_candidate_routing_raises():
    planner = large_frontier()
    planner._build_routing_tree = Mock(side_effect=RuntimeError('injected allocation failure'))
    with pytest.raises(RuntimeError,match='allocation failure'):
        planner.select_frontier((3.05,10.05))
    assert planner._routing_batch is None


def test_explicit_small_search_budget_keeps_bounded_astar_failure():
    planner = large_frontier(ExplorerConfig(max_expansions=2))
    planner._build_routing_tree = Mock(side_effect=AssertionError('ignored small budget'))
    assert planner.select_frontier((3.05,10.05)) is None
    assert planner.last_reason == 'search_budget_exhausted'
    assert planner._routing_batch is None
    planner._build_routing_tree.assert_not_called()


def test_tree_has_no_nodes_across_a_disconnected_or_diagonal_obstacle_barrier():
    data = np.full((40,40),100,dtype=np.int16)
    data[3:18,3:18] = 0
    data[18:34,18:34] = 0  # only a diagonal corner touches the starting room
    cfg = ExplorerConfig(inflation_radius=.01,gap_closing_radius=0.,footprint_seed_radius=0.)
    planner = prepared(data,(1.05,1.05),cfg)
    start = planner.world_to_cell((1.05,1.05))
    index,flat,_,_ = planner._build_routing_tree(start)
    assert index[25,25] == -1
    assert np.all(planner.reachable.ravel()[flat])
    assert flat.size == np.count_nonzero(planner.reachable)


def test_map_update_and_reset_invalidate_any_old_predecessor_tree():
    planner = large_frontier()
    start = planner.world_to_cell((3.05,10.05))
    planner._routing_batch = planner._new_routing_batch((3.05,10.05),8)
    assert planner._batch_route_cells(start,planner.world_to_cell((18.05,10.05)))
    changed = planner.data.copy()
    changed[10,10] = 100
    assert planner.update_map(changed,.1)
    assert planner._routing_batch is None
    planner._routing_batch = {'key':None,'tree':'sentinel'}
    planner.reset()
    assert planner._routing_batch is None


def test_safe_straight_routes_do_not_allocate_a_tree_even_in_a_large_batch():
    planner = large_frontier()
    planner._routing_batch = planner._new_routing_batch((3.05,10.05),8)
    planner._build_routing_tree = Mock(side_effect=AssertionError('unnecessary tree'))
    plan = planner.plan_to_goal((3.05,10.05),(5.05,10.05))
    assert plan is not None
    planner._build_routing_tree.assert_not_called()


def test_different_source_does_not_reuse_a_cached_tree():
    planner = large_frontier()
    planner._routing_batch = planner._new_routing_batch((3.05,10.05),8)
    planner._astar = Mock(wraps=planner._astar)
    planner._build_routing_tree = Mock(side_effect=AssertionError('reused wrong source'))
    plan = planner.plan_to_goal((3.05,9.05),(18.05,9.05))
    assert plan is not None
    assert planner._astar.call_count == 1
    planner._build_routing_tree.assert_not_called()


def test_batch_size_never_exceeds_map_and_aggregate_candidate_budget():
    planner = FrontierPlanner()
    planner.reachable = np.ones((491,491),dtype=bool)
    assert planner._new_routing_batch((0.,0.),2) is None  # 241081 > 2*120000
