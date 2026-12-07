"""Independent articulated scenarios; no fixed-lidar pose stands in for chassis."""
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from fzsd_sentry_hardware.geometry import inverse, transform, lio_extrinsic
from fzsd_sentry_hardware.gimbal_geometry import (
    mount_chain, articulated_poses, chassis_twist, reference_velocity)

ROOT = Path(__file__).resolve().parents[3]
URDF = ROOT / 'config/gimbal_mount_reference.urdf'


def rotation(angle):
    return transform(orientation=Rotation.from_euler('z', angle).as_quat())


def test_missing_joint_feedback_never_defaults_to_zero():
    with pytest.raises(ValueError, match='missing measured joint'):
        mount_chain(URDF, 'base_footprint', 'front_mid360')


def test_invalid_reference_is_rejected_instead_of_rotating_commands():
    value = np.eye(4)
    value[0, 0] = float('nan')
    with pytest.raises(ValueError, match='invalid rigid'):
        reference_velocity([1., 0.], value)


def test_legacy_reference_mount_includes_pivot_and_roll_once():
    result = mount_chain(URDF, 'base_footprint', 'front_mid360', {'gimbal_yaw_joint': 0.})
    np.testing.assert_allclose(result[:3, 3], [.04541, .19059, .4936])
    np.testing.assert_allclose(result[:3, :3] @ [1., 0., 0.], [1., 0., 0.], atol=1e-12)
    np.testing.assert_allclose(result[:3, :3] @ [0., 0., 1.], [0., 2**-.5, 2**-.5])


@pytest.mark.parametrize('joint', [0., .7, np.pi/2, -np.pi, 2*np.pi])
def test_only_gimbal_rotates_chassis_center_does_not_orbit(joint):
    body = transform((2., -3., .1), Rotation.from_euler('xyz', [.1, -.05, 1.2]).as_quat())
    bg = mount_chain(URDF, 'base_footprint', 'gimbal_yaw', {'gimbal_yaw_joint': joint})
    gl = mount_chain(URDF, 'gimbal_yaw', 'front_mid360')
    il = lio_extrinsic(ROOT / 'config/point_lio_mid360.yaml')
    measured_imu = body @ bg @ gl @ inverse(il)
    gimbal, chassis = articulated_poses(measured_imu, gl, il, bg)
    np.testing.assert_allclose(chassis, body, atol=1e-12)
    np.testing.assert_allclose(gimbal, body @ bg, atol=1e-12)


def test_joint_motion_removed_from_both_gyro_and_offset_sensor_velocity():
    bg = mount_chain(URDF, 'base_footprint', 'gimbal_yaw', {'gimbal_yaw_joint': .8})
    gi = mount_chain(URDF, 'gimbal_yaw', 'front_mid360')
    bi = bg @ gi
    rate = 1.7
    sensor_linear_body = np.cross([0., 0., rate], bg[:3, :3] @ gi[:3, 3])
    vi = bi[:3, :3].T @ sensor_linear_body
    wi = bi[:3, :3].T @ np.array([0., 0., rate])
    velocity, angular = chassis_twist(vi, wi, bg, gi, [0., 0., 1.], rate)
    np.testing.assert_allclose(velocity, 0., atol=1e-12)
    np.testing.assert_allclose(angular, 0., atol=1e-12)


def test_chassis_spins_beneath_world_fixed_gimbal():
    # At this instant the sensor has no angular motion, while joint encoder
    # reports equal/opposite motion to the chassis. Both quantities are needed.
    bg = mount_chain(URDF, 'base_footprint', 'gimbal_yaw', {'gimbal_yaw_joint': -.5})
    gi = mount_chain(URDF, 'gimbal_yaw', 'front_mid360')
    velocity, angular = chassis_twist([0., 0., 0.], [0., 0., 0.], bg, gi, [0., 0., 1.], -1.2)
    np.testing.assert_allclose(velocity, 0., atol=1e-12)
    np.testing.assert_allclose(angular, [0., 0., 1.2], atol=1e-12)


def test_translation_and_command_frames_remain_distinct():
    bg = mount_chain(URDF, 'base_footprint', 'gimbal_yaw', {'gimbal_yaw_joint': np.pi/2})
    gi = mount_chain(URDF, 'gimbal_yaw', 'front_mid360')
    bi = bg @ gi
    velocity, angular = chassis_twist(bi[:3, :3].T @ [1., .3, 0.], [0., 0., 0.], bg, gi, [0., 0., 1.], 0.)
    np.testing.assert_allclose(velocity, [1., .3, 0.], atol=1e-12)
    np.testing.assert_allclose(angular, 0., atol=1e-12)
    np.testing.assert_allclose(reference_velocity([1., 0.], rotation(0.)), [1., 0.], atol=1e-12)
    np.testing.assert_allclose(reference_velocity([1., 0.], rotation(np.pi/2)), [0., -1.], atol=1e-12)
