"""Regression checks for the optional Cartesian omni model (no ROS needed).

Run: python3 -m pytest -q example/fzsd2026/test_omni_cartesian.py
The obstacle test deliberately gives a small side preference: a perfectly
symmetric straight reference has a stationary local optimum in a local MPC.
"""
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from neupan import neupan  # noqa: E402


def planner(mode="cartesian", *, obstacles=False):
    config = yaml.safe_load((HERE / "planner.yaml").read_text())
    robot = dict(config["robot"])
    robot.pop("omni_control", None)
    if mode is not None:
        robot["omni_control"] = mode
    robot["max_speed"] = [2.2, 2.2]
    robot["max_acce"] = [2.0, 2.0]
    pan = dict(config["pan"])
    if not obstacles:
        pan.update(dune_max_num=0, nrmp_max_num=0)
    return neupan.init_from_yaml(
        str(HERE / "planner.yaml"), robot=robot, pan=pan,
        ref_speed=2.0, collision_stop=False,
        adjust={"q_s": 2.0, "p_u": 1.0, "eta": 12.0,
                "d_min": 0.15, "d_max": 0.65, "ro_obs": 250, "bk": 0.5})


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, math.pi])
def test_world_velocity_rotates_with_travel_direction(yaw):
    p = planner()
    speeds = []
    for direction in [0.0, math.pi / 2, math.pi, -math.pi / 2, math.pi / 4]:
        unit = np.array([math.cos(direction), math.sin(direction)])
        state = np.array([[0.0], [0.0], [yaw]])
        goal = np.r_[5.0 * unit, yaw].reshape(3, 1)
        p.update_initial_path_from_goal(state, goal)
        p.reset()
        action, _ = p(state, None)
        v = action[:, 0]
        speeds.append(np.linalg.norm(v))
        assert np.dot(v, unit) > 1.8
        assert abs(unit[0] * v[1] - unit[1] * v[0]) < 0.002
        assert np.linalg.norm(v) <= 2.201
    assert max(speeds) - min(speeds) < 0.002


def test_omni_default_still_matches_explicit_polar():
    default, explicit = planner(None), planner("polar")
    assert not default.robot.omni_cartesian
    state = np.array([[0.0], [0.0], [math.pi / 2]])
    goal = np.array([[3.0], [-4.0], [0.0]])
    actions = []
    for p in (default, explicit):
        p.update_initial_path_from_goal(state, goal)
        p.reset()
        actions.append(p(state, None)[0])
    np.testing.assert_allclose(actions[0], actions[1], atol=1e-5, rtol=1e-5)


@pytest.mark.parametrize("gear", [1.0, -1.0])
def test_reverse_path_velocity_uses_geometric_direction(gear):
    p = planner()
    p.set_initial_path([np.array([[-i * 0.2], [0.0], [0.0], [gear]])
                        for i in range(31)])
    p.reset()
    state = np.zeros((3, 1))
    _, _, ref_state, ref_velocity = p.ipath.generate_nom_ref_state(
        state, p.cur_vel_array, p.ref_speed)
    assert ref_state[0, 1] < ref_state[0, 0]
    assert ref_velocity[0, 0] < -1.99
    action, _ = p(state, None)
    assert action[0, 0] < -1.8


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, math.pi])
def test_dune_avoids_obstacle_beyond_small_reference_bias(angle):
    p = planner(obstacles=True)
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    state = np.array([[0.0], [0.0], [angle]])
    # This reference clips the cylinder after accounting for the robot footprint.
    # NeuPAN must increase lateral clearance itself, rather than just track it.
    route = [[0.0, 0.0], [1.0, -0.25], [3.0, -0.25], [5.0, 0.0]]
    p.update_initial_path_from_waypoints([
        np.r_[rotation @ xy, angle].reshape(3, 1) for xy in route])
    p.reset()
    azimuth = np.linspace(0.0, 2.0 * math.pi, 80, endpoint=False)
    points = rotation @ np.vstack([2.0 + 0.35 * np.cos(azimuth),
                                  0.35 * np.sin(azimuth)])
    cloud = np.vstack([points, np.full(len(azimuth), 0.25)])
    min_clearance, max_lateral, travelled = math.inf, 0.0, 0.0
    arrived = False
    for _ in range(80):
        action, info = p(state, cloud)
        state[:2] += 0.1 * action
        travelled += float(np.linalg.norm(0.1 * action))
        body_points = rotation.T @ (cloud[:2] - state[:2])
        gap = np.maximum(np.abs(body_points) - np.array([[0.3], [0.25]]), 0.0)
        min_clearance = min(min_clearance, float(np.linalg.norm(gap, axis=0).min()))
        max_lateral = max(max_lateral, abs(float((rotation.T @ state[:2])[1, 0])))
        if info["arrive"]:
            arrived = True
            break
    assert arrived
    assert min_clearance > 0.40
    assert max_lateral > 0.80
    assert travelled < 6.2


def test_dense_reference_uses_nearest_forward_sample_not_first_within_threshold():
    from neupan.blocks.initial_path import InitialPath
    path=InitialPath.__new__(InitialPath)
    path.point_index=0;path.curve_index=0
    path.curve_list=[[np.array([[i*.06],[0.],[0.],[1.]]) for i in range(30)]]
    state=np.array([[.089],[0.],[0.]])
    gap=path.closest_point(state,threshold=.10,ind_range=10)
    assert path.point_index==1
    assert gap==pytest.approx(.029)
    # The pointer stays forward-only, including beside a self-crossing route.
    state[0,0]=.241
    path.closest_point(state,threshold=.10,ind_range=10)
    assert path.point_index==4
    state[0,0]=.06
    path.closest_point(state,threshold=.10,ind_range=10)
    assert path.point_index==4
