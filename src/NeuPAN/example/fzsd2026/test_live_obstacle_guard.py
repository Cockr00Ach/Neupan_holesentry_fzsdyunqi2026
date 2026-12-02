"""Observed-only masks retain unknown space and constrain actual wall approaches."""
import math
from unittest.mock import Mock

import numpy as np
import pytest

from global_planner import GlobalPlanner
from local_grid import LocalGrid


def wall_guard():
    occupied = np.zeros((100,100),dtype=bool)
    occupied[:,50] = True  # world x=[0,.1], world y=[-5,5]
    return GlobalPlanner.from_obstacle_mask(occupied,.1,(-5.,-5.))


def test_mask_factory_never_loads_pgm_and_converts_world_rows(monkeypatch):
    load = Mock(side_effect=AssertionError('mask guard read a file'))
    monkeypatch.setattr(GlobalPlanner,'_load_map',load)
    occupied = np.zeros((30,40),dtype=bool)
    occupied[7,11] = True
    guard = GlobalPlanner.from_obstacle_mask(occupied,.1,(-2.,-1.))
    assert guard.map_yaml_path is None and not guard.guard_map_boundary
    assert guard._is_obstacle(*guard.world_to_grid((-.85,-.25)),guard.obstacle)
    assert not guard._is_obstacle(*guard.world_to_grid((-.85,1.25)),guard.obstacle)
    occupied[:] = False
    assert guard.obstacle.sum() == 1  # a cached snapshot, not an alias
    load.assert_not_called()


@pytest.mark.parametrize('center',[(0.,0.),(.01,.01),(.99,.99),(-2.,3.),(2.,-.5)])
def test_empty_observation_mask_has_no_unknown_or_window_walls(center):
    guard = GlobalPlanner.from_obstacle_mask(np.zeros((10,10),dtype=bool),.1,(0.,0.))
    desired = np.array([1.8,-.6])
    np.testing.assert_array_equal(guard.constrain_velocity(center,desired,desired),desired)
    assert not guard.obstacle.any() and np.isinf(guard.distance).all()


def test_approaching_observed_wall_brakes_normal_but_preserves_tangent():
    guard = wall_guard()
    safe = guard.constrain_velocity((-.8,0.),(1.8,.6),(1.2,0.),
        footprint_radius=math.hypot(.3,.25)+.30,reaction_time=.35)
    assert safe[0] == 0.
    assert safe[1] == pytest.approx(.6)


@pytest.mark.parametrize('desired',[(-1.2,0.),(0.,1.3),(-.8,.7)])
def test_motion_away_from_or_parallel_to_close_wall_is_retained(desired):
    guard = wall_guard()
    safe = guard.constrain_velocity((-.65,0.),desired,(0.,0.),
        footprint_radius=math.hypot(.3,.25)+.30,reaction_time=.35)
    np.testing.assert_allclose(safe,desired)


def test_finite_observed_wall_does_not_become_an_infinite_wall():
    mask = np.zeros((100,100),dtype=bool)
    mask[48:52,50] = True
    guard = GlobalPlanner.from_obstacle_mask(mask,.1,(-5.,-5.))
    np.testing.assert_allclose(guard.constrain_velocity((-.2,1.4),(1.8,0.),(1.8,0.),
        footprint_radius=.69,reaction_time=.35),(1.8,0.))


def test_real_obstacle_at_window_edge_still_has_its_outward_face():
    mask = np.zeros((20,20),dtype=bool)
    mask[:,0] = True  # observed real wall at the left edge, not an unknown border
    guard = GlobalPlanner.from_obstacle_mask(mask,.1,(0.,-1.))
    safe = guard.constrain_velocity((-.7,0.),(1.8,.3),(1.2,0.),
                                   footprint_radius=.69,reaction_time=.35)
    assert safe[0] == 0. and safe[1] == pytest.approx(.3)


@pytest.mark.parametrize('mask,resolution,origin',[
    (np.array([[-1,0,100]]),.1,(0.,0.)),
    (np.array([[float('nan')]]),.1,(0.,0.)),
    (np.zeros((1,1)),0.,(0.,0.)),
    (np.zeros((1,1)),.1,(0.,0.,.5)),
])
def test_factory_rejects_probability_unknown_codes_and_invalid_geometry(mask,resolution,origin):
    with pytest.raises(ValueError):
        GlobalPlanner.from_obstacle_mask(mask,resolution,origin)


def test_live_mask_guard_braking_rollout_keeps_independent_body_clearance():
    guard = wall_guard()
    dt,latency,acceleration = .02,.15,1.5
    queue = [1.8]*int(math.ceil(latency/dt))
    position,velocity = -3.,1.8
    minimum = float('inf')
    for _ in range(350):
        safe = guard.constrain_velocity((position,0.),(1.8,0.),(velocity,0.),
            footprint_radius=math.hypot(.3,.25)+.30,reaction_time=.35)
        queue.append(float(safe[0]))
        target = queue.pop(0)
        velocity += float(np.clip(target-velocity,-acceleration*dt,acceleration*dt))
        position += velocity*dt
        # Independent box-to-vertical-wall geometry, not guard distance queries.
        minimum = min(minimum,-position-.30)
    assert minimum > .25
    assert abs(velocity) < .01


def test_recent_hit_decay_is_precise_at_real_wall_clock_magnitude():
    grid = LocalGrid(resolution=.1,size=(4.,4.),center=(0.,0.),decay=6.)
    stamp = 1_800_000_001.125
    points = np.array([[1.],[0.],[.25]])
    grid.update(points,stamp)
    assert grid.last_seen.dtype == np.float64
    assert grid.occupied(stamp=stamp+5.999).sum() == 1
    assert grid.occupied(stamp=stamp+6.001).sum() == 0
    grid.update(points,stamp+6.2)
    assert grid.occupied(stamp=stamp+6.201).sum() == 1
