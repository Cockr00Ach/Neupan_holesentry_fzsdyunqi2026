"""Sparse near-field echoes must not accumulate indefinitely into map walls."""
from pathlib import Path
import json
import numpy as np
from web.map_builder import GridMapper


def timed_mapper():
    return GridMapper(.05, (8., 8.), (0., 0.), 3, .5, .85)


def cell(mapper, point):
    x, y = mapper.world_to_cell(np.asarray(point)[:2])
    return y, x


def test_isolated_near_echoes_expire_but_distant_sparse_obstacles_keep_fusing():
    mapper = timed_mapper()
    near, far = np.array([[.5, .1, .12]]), np.array([[2., .1, .2]])
    for stamp in (1., 3., 5., 7.):
        mapper.update_observations(np.vstack([near, far]), None, stamp, (0., 0.))
        assert not mapper.occupied()[cell(mapper, near[0])]
        assert not mapper.free()[cell(mapper, near[0])]
    assert mapper.occupied()[cell(mapper, far[0])]


def test_current_low_pole_is_confirmed_after_three_fresh_frames_even_on_old_free_floor():
    mapper = timed_mapper(); pole = np.array([[.5, .1, .12]])
    for stamp in np.arange(1., 2., .1):
        mapper.update_observations(None, pole, float(stamp), (0., 0.))
    assert mapper.free()[cell(mapper, pole[0])]
    for i, stamp in enumerate((3., 3.16, 3.32)):
        mapper.update_observations(pole, None, stamp, (0., 0.))
        assert not mapper.free()[cell(mapper, pole[0])]
        assert bool(mapper.occupied()[cell(mapper, pole[0])]) == (i == 2)
    # Confirmed real map objects persist without continuous LiDAR coverage.
    mapper.update_observations(None, None, 10., (0., 0.))
    assert mapper.occupied()[cell(mapper, pole[0])]
    for stamp in np.arange(11., 13., .1):
        mapper.update_observations(None, pole, float(stamp), (0., 0.))
    assert mapper.free()[cell(mapper, pole[0])]


def test_duplicate_returns_and_clock_reset_do_not_fabricate_confirmation():
    mapper = timed_mapper(); point = np.array([[.5, .1, .12]])
    far = np.array([[2., .1, .12]])
    mapper.update_observations(np.vstack([np.repeat(point, 100, axis=0), far]),
                               None, 10., (0., 0.))
    assert mapper.hit_counts[cell(mapper, point[0])] == 1
    mapper.update_observations(np.vstack([point, far]), None, 1., (0., 0.))
    assert mapper.hit_counts[cell(mapper, point[0])] == 1
    assert not mapper.occupied().any()
    assert mapper.hit_counts[cell(mapper, far[0])] == 2  # distant fusion is unchanged


def test_measured_full_rate_evidence_removes_near_ghosts_without_erasing_far_walls():
    root = Path(__file__).resolve().parents[1]/'verification/2026-12-09/near_body_residual'
    with np.load(root/'full_rate_evidence.npz') as capture:
        occupied, free, oo, fo, times = (capture[k] for k in
            ('occupied', 'free', 'occupied_offsets', 'free_offsets', 'stamps'))
    pose = json.loads((root/'evidence_state.json').read_text())['status']['pose']
    old = GridMapper(.05, (40., 30.), (0., 0.), 3)
    new = GridMapper(.05, (40., 30.), (0., 0.), 3, .5, .85)
    previous = -np.inf
    for i, stamp in enumerate(times):
        if stamp-previous < .15:  # actual ROS map-node intake interval
            continue
        previous = stamp
        def points(ids):
            return np.c_[-20+(ids % 800+.5)*.05, -15+(ids//800+.5)*.05,
                         np.full(len(ids), .12)]
        obs, floor = points(occupied[oo[i]:oo[i+1]]), points(free[fo[i]:fo[i+1]])
        old.update_observations(obs, floor)
        new.update_observations(obs, floor, float(stamp), pose[:2])
    yy, xx = np.indices(old.logodds.shape)
    dx, dy = -20+(xx+.5)*.05-pose[0], -15+(yy+.5)*.05-pose[1]
    c, s = np.cos(pose[2]), np.sin(pose[2])
    x, y = c*dx+s*dy, -s*dx+c*dy
    strip = (np.abs(x) < .45) & (y > .3) & (y < .7)
    assert np.count_nonzero(old.occupied() & strip) >= 3
    assert not (new.occupied() & strip).any()
    far = np.hypot(dx, dy) > 1.5
    np.testing.assert_array_equal(new.occupied()[far], old.occupied()[far])
