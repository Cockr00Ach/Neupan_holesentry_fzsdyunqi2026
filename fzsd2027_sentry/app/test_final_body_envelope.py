"""The user-confirmed final footprint includes margin and chassis rotation."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from lidar_geometry import body_self_mask, fixed_mount, resolve_body_filter
from runtime.sensor_config import load_profile
from fzsd_sentry_hardware.geometry import remove_self_returns

ROOT = Path(__file__).resolve().parents[1]


def test_real_geometry_and_planning_share_final_sixty_cm_extent():
    sensor = load_profile(ROOT/'config/mid360.yaml')
    planner = yaml.safe_load((ROOT/'config/planner_robot.yaml').read_text())['robot']
    nav = yaml.safe_load((ROOT/'config/robot.yaml').read_text())['/**']['ros__parameters']
    boxes, margin = resolve_body_filter(sensor, ROOT/'config')
    bounds = np.array(boxes).reshape(-1, 6)
    np.testing.assert_allclose(bounds[0, [0, 1, 3, 4]], [-.3, -.3, .3, .3])
    assert planner['length'] == planner['width'] == .6
    assert margin == nav['self_filter_margin'] == 0.
    assert sensor['self_filter_rotation_covered'] and not sensor['self_filter_yaw_swept']
    assert nav['footprint_radius'] == nav['local_inflation'] == nav['inflation_radius'] == .3
    assert nav['map_guard_margin'] == nav['local_guard_margin'] == 0.


def test_self_returns_inside_final_box_are_removed_and_outside_hazards_survive():
    sensor = load_profile(ROOT/'config/mid360.yaml')
    boxes, margin = resolve_body_filter(sensor, ROOT/'config')
    mount = fixed_mount(sensor['mount_urdf'], sensor['base_frame'], 'front_mid360')
    # Include old gaps between individual components: the new confirmed envelope
    # is solid. Probe just outside EACH edge to catch accidental re-inflation.
    body = np.array([[.299, .299, .2], [-.299, -.299, .4], [0., 0., .5],
                     [.301, 0., .12], [-.301, 0., .12], [0., .301, .12],
                     [0., -.301, .12], [.4, 0., .3], [0., 0., .56]])
    np.testing.assert_array_equal(body_self_mask(body, boxes, margin,
        yaw_swept=sensor['self_filter_yaw_swept']), [True]*3+[False]*6)
    raw = (body-mount[:3, 3]) @ mount[:3, :3]
    filtered, removed = remove_self_returns(raw, mount, boxes, margin,
        yaw_swept=sensor['self_filter_yaw_swept'])
    assert removed == 3
    np.testing.assert_allclose(filtered, raw[3:])


@pytest.mark.parametrize('override', [{'self_filter_yaw_swept': True}, {'self_filter_margin': .02}])
def test_final_envelope_rejects_accidental_second_expansion(tmp_path, override):
    sensor = load_profile(ROOT/'config/mid360.yaml')
    sensor['body_filter'] = str(ROOT/'config'/sensor['body_filter'])
    sensor.update(override)
    path = tmp_path/'sensor.yaml'
    path.write_text(yaml.safe_dump(sensor))
    with pytest.raises(ValueError, match='must not be swept or inflated again'):
        load_profile(path)
