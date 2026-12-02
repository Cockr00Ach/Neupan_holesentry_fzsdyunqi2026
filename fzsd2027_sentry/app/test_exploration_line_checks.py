"""Collision checks retain their pre-optimization supercover semantics."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest

from autonomous_mapper import FrontierPlanner


def reference():
    path = Path(__file__).parent/'validation/2026-12-02/exploration_speed/vector_line_reference.py'
    spec = importlib.util.spec_from_file_location('vector_line_reference', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.vector_line_clear


@pytest.mark.parametrize('yaw', [0., .7, -1.2])
def test_scalar_collision_checker_matches_frozen_supercover_on_random_segments(yaw):
    rng = np.random.default_rng(1368)
    planner = FrontierPlanner()
    planner.update_map(np.zeros((35,45),dtype=np.int16),.1,(-2.,-1.,yaw))
    original = reference()
    for density in (0., .08, .3):
        mask = rng.random((35,45)) >= density
        planner.navigation = mask
        for _ in range(600):
            cells = rng.uniform((-1.,-1.),(46.,36.),(2,2))
            # Include integer corners and negative-direction closed endpoints.
            if rng.random() < .5:
                cells[1] = np.round(cells[1])
            c,s = np.cos(yaw),np.sin(yaw)
            world = cells*.1@np.array([[c,s],[-s,c]])+[-2.,-1.]
            assert planner._line_clear(*world) == original(planner,*world)


def test_corner_squeeze_and_endpoint_contact_remain_blocked():
    planner = FrontierPlanner()
    planner.update_map(np.zeros((20,20),dtype=np.int16),1.)
    mask = np.ones((20,20),dtype=bool)
    planner.navigation = mask
    mask[5,6] = False
    assert not planner._line_clear((5.5,5.5),(6.5,6.5))
    assert not planner._line_clear((5.5,5.5),(6.,6.))
    mask[5,6] = True
    assert planner._line_clear((5.5,5.5),(6.5,6.5))
    assert planner._line_clear((5.5,5.5),(6.,5.))


def test_long_open_line_and_crossing_wall_remain_validated():
    planner = FrontierPlanner()
    planner.update_map(np.zeros((600,800),dtype=np.int16),.05,(-20.,-15.))
    planner.navigation = np.ones((600,800),dtype=bool)
    assert planner._line_clear((-19.975,-14.975),(19.975,14.975))
    planner.navigation[300,:] = False
    assert not planner._line_clear((-19.975,-14.975),(19.975,14.975))
