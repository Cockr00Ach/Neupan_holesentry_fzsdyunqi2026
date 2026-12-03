"""Counterexamples for tilted mounting, frame origins, and source-time data."""
import math
import struct
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from fzsd_sentry_hardware.geometry import (
    PoseHistory, align_map_pose, decode_xyz, fixed_mount, imu_to_base_pose,
    imu_to_base_twist, inverse, lio_extrinsic, navigation_points,
    navigation_sensor_tf, planar_transform, quaternion, transform, yaw,
)


def mounted():
    return transform((.15, -.02, .506), Rotation.from_euler('xyz', [-math.pi/4, 0., 0.]).as_quat())


def apply(matrix, points):
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def test_minus_45_degree_mount_does_not_turn_flat_floor_into_obstacle():
    base_lidar = mounted()
    floor_base = np.array([[1., -.8, 0.], [1., .8, 0.], [3., -.8, 0.], [3., .8, 0.]])
    raw_lidar = apply(inverse(base_lidar), floor_base)
    # A simple z+lidar_height check on this tilted raw cloud invents tall walls.
    assert np.ptp(raw_lidar[:, 2]+.506) > 1.
    corrected = navigation_points(raw_lidar, base_lidar, np.eye(4), .506)
    np.testing.assert_allclose(corrected[:, 2]+.506, 0., atol=1.e-12)
    np.testing.assert_allclose(corrected[:, :2], floor_base[:, :2], atol=1.e-12)


def test_roll_pitch_leveling_and_virtual_tf_preserve_actual_world_points():
    base_lidar = mounted()
    odom_base = transform((5., -2., .8), Rotation.from_euler('xyz', [.23, -.17, .8]).as_quat())
    raw_lidar = np.array([[1., -.4, 0.], [2., 1., .2], [-1., .6, -.8]])
    nav = navigation_points(raw_lidar, base_lidar, odom_base, .506)
    actual_world = apply(odom_base @ base_lidar, raw_lidar)
    # This is exactly the legacy planner's yaw-only XY conversion.
    planner_world = apply(planar_transform((odom_base[0, 3], odom_base[1, 3], yaw(odom_base))), nav)
    np.testing.assert_allclose(planner_world[:, :2], actual_world[:, :2], atol=1.e-12)
    np.testing.assert_allclose(nav[:, 2]+.506, actual_world[:, 2]-odom_base[2, 3], atol=1.e-12)
    # RViz's full TF chain must place the processed cloud at the same real points.
    rviz_world = apply(odom_base @ navigation_sensor_tf(odom_base, .506), nav)
    np.testing.assert_allclose(rviz_world, actual_world, atol=1.e-12)


def test_imu_pose_is_not_misidentified_as_lidar_or_base_origin():
    base_lidar = mounted()
    imu_lidar = transform((-.011, -.02329, .04412))
    base_imu = base_lidar @ inverse(imu_lidar)
    expected_base = transform((4., 2., .1), Rotation.from_euler('xyz', [.1, .2, 1.2]).as_quat())
    reported_imu = expected_base @ base_imu
    recovered = imu_to_base_pose(reported_imu, base_imu)
    np.testing.assert_allclose(recovered, expected_base, atol=1.e-12)
    assert np.linalg.norm(reported_imu[:3, 3]-expected_base[:3, 3]) > .4


def test_turning_twist_removes_imu_lever_arm_velocity():
    base_imu = mounted() @ inverse(transform((-.011, -.02329, .04412)))
    actual_linear = np.array([1.2, -.3, .04])
    actual_angular = np.array([.1, -.2, 1.4])
    imu_linear = base_imu[:3, :3].T @ (actual_linear+np.cross(actual_angular, base_imu[:3, 3]))
    imu_angular = base_imu[:3, :3].T @ actual_angular
    linear, angular = imu_to_base_twist(imu_linear, imu_angular, base_imu)
    np.testing.assert_allclose(linear, actual_linear, atol=1.e-12)
    np.testing.assert_allclose(angular, actual_angular, atol=1.e-12)
    assert np.linalg.norm(base_imu[:3, :3] @ imu_linear-actual_linear) > .15


def test_initial_pose_aligns_nonzero_local_origin_and_heading():
    local_base = transform((10., -4., .6), Rotation.from_euler('xyz', [.1, -.2, -2.9]).as_quat())
    desired = [3., 5., 2.8]
    map_odom = align_map_pose(local_base, desired)
    map_base = map_odom @ local_base
    np.testing.assert_allclose(map_base[:2, 3], desired[:2], atol=1.e-12)
    assert math.atan2(math.sin(yaw(map_base)-desired[2]), math.cos(yaw(map_base)-desired[2])) == pytest.approx(0.)
    assert map_base[2, 3] == pytest.approx(.6)
    assert not np.allclose(map_odom, np.eye(4))


def test_history_uses_scan_time_short_arc_and_bounded_extrapolation():
    history = PoseHistory()
    for stamp, x, degrees in [(1., 0., 179.), (1.1, 1., -179.)]:
        history.add(stamp, transform((x, 0., 0.), Rotation.from_euler('z', degrees, degrees=True).as_quat()),
                    (1., 0., 0.), (0., 0., .5))
    halfway = history.at(1.05)
    assert halfway[0, 3] == pytest.approx(.5)
    assert abs(abs(yaw(halfway))-math.pi) < 1.e-12
    assert history.at(.999) is None
    assert history.at(1.16) is not None
    assert history.at(1.161) is None
    assert history.at(float('nan')) is None


def test_history_clock_restart_drops_previous_poses():
    history = PoseHistory()
    history.add(100., transform((100., 0., 0.)), (0., 0., 0.), (0., 0., 0.))
    assert history.add(1., transform((1., 0., 0.)), (0., 0., 0.), (0., 0., 0.))
    assert len(history.rows) == 1
    assert history.at(100.) is None
    assert history.at(1.)[0, 3] == pytest.approx(1.)


@pytest.mark.parametrize('bad', [[0., 0., 0., 0.], [0., 0., float('nan'), 1.], [0., 0., 0., float('inf')]])
def test_invalid_quaternion_rejected(bad):
    with pytest.raises(ValueError):
        quaternion(bad)


def test_nan_data_is_not_propagated_into_navigation_cloud():
    points = np.array([[1., 0., 0.], [float('nan'), 0., 0.], [0., float('inf'), 0.]])
    out = navigation_points(points, mounted(), np.eye(4), .506)
    assert out.shape == (1, 3)
    assert np.isfinite(out).all()


def test_pointcloud_endian_offsets_and_row_padding():
    expected = np.array([[1., 2., 3.], [4., 5., 6.], [7., 8., 9.], [10., 11., 12.]])
    data = bytearray(72)
    for index, point in enumerate(expected):
        offset = (index//2)*36+(index % 2)*16+4
        struct.pack_into('>fff', data, offset, *point)
    message = SimpleNamespace(
        fields=[SimpleNamespace(name=name, offset=4+index*4, datatype=7, count=1)
                for index, name in enumerate(('x', 'y', 'z'))],
        height=2, width=2, point_step=16, row_step=36, is_bigendian=True, data=bytes(data))
    np.testing.assert_allclose(decode_xyz(message), expected)
    message.data = bytes(data[:-1])
    with pytest.raises(ValueError, match='truncated'):
        decode_xyz(message)


def test_fixed_urdf_and_point_lio_extrinsic_are_distinct_transforms(tmp_path):
    urdf = tmp_path/'mount.urdf'
    urdf.write_text('''<robot name="test"><joint type="fixed" name="mount">
      <parent link="base_footprint"/><child link="front_mid360"/>
      <origin xyz=".15 -.02 .506" rpy="-.7853981633974483 0 0"/>
      </joint></robot>''')
    np.testing.assert_allclose(fixed_mount(urdf, 'base_footprint', 'front_mid360'), mounted(), atol=1.e-12)
    config = tmp_path/'lio.yaml'
    config.write_text('''/**:
  ros__parameters:
    mapping:
      extrinsic_T: [-.011, -.02329, .04412]
      extrinsic_R: [1., 0., 0., 0., 1., 0., 0., 0., 1.]
''')
    extrinsic = lio_extrinsic(config)
    np.testing.assert_allclose(extrinsic[:3, 3], [-.011, -.02329, .04412])
    assert not np.allclose(extrinsic, mounted())
    with pytest.raises(ValueError, match='No fixed'):
        fixed_mount(urdf, 'wrong_frame', 'front_mid360')


def test_bad_rotation_calibration_is_not_silently_normalized(tmp_path):
    config = tmp_path/'lio.yaml'
    config.write_text('''/**:
  ros__parameters:
    mapping.extrinsic_T: [0., 0., 0.]
    mapping.extrinsic_R: [1., 0., 0., 0., 2., 0., 0., 0., 1.]
''')
    with pytest.raises(ValueError, match='proper rotation'):
        lio_extrinsic(config)
