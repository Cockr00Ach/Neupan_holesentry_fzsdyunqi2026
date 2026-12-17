"""Exercise the actual odometry callback with enabled/disabled LIO gates."""
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from pathlib import Path
from nav_msgs.msg import Odometry

from fzsd_sentry_hardware.geometry import MotionMonitor, PoseHistory
from fzsd_sentry_hardware.sensor_adapter import SensorAdapter


def adapter(motion=False, inertial=False):
    monitor = MotionMonitor()
    monitor.observe = Mock(wraps=monitor.observe)
    return NS(
        p=dict(lio_frame='camera_init', lio_child_frame='body',
               require_lio_motion_check=motion, require_inertial_rotation_check=inertial,
               alignment_required=False, odom_frame='odom', base_frame='gimbal_navigation_base',
               map_frame='map'),
        counts=dict(lio_odometry=0, rejected_odometry=0, clock_resets=0, odometry=0),
        valid_stamp=lambda stamp: True, base_imu=np.eye(4), map_odom=np.eye(4),
        history=PoseHistory(), motion=monitor,
        inertial=NS(fault='lio_rotation_disagrees_with_raw_imu',
                    observe=Mock(return_value='lio_rotation_disagrees_with_raw_imu')),
        last_input_wall={}, last_input_stamp={}, pending_clouds=deque(), aligned=True,
        alignment_source='configured_transform',
        height_aligned=False, apply_initial_pose=Mock(), local_odom_pub=Mock(),
        odom_pub=Mock(), tf=Mock(), drain_clouds=Mock(), get_logger=Mock())


def measured_odom(stamp=1):
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'camera_init', 'body'
    msg.header.stamp.sec = stamp
    msg.pose.pose.orientation.w = 1.
    msg.pose.pose.position.x = 100.
    msg.twist.twist.linear.x = 20.
    msg.twist.twist.angular.z = 25.
    return msg


def test_disabled_gates_publish_high_performance_motion_and_large_pose_change():
    node = adapter()
    msg = measured_odom()
    SensorAdapter.odometry(node, msg)
    msg.header.stamp.nanosec = 20_000_000
    msg.pose.pose.position.x = 200.
    SensorAdapter.odometry(node, msg)
    node.motion.observe.assert_not_called()
    node.inertial.observe.assert_not_called()
    assert node.counts['odometry'] == 2 and node.counts['rejected_odometry'] == 0
    assert node.aligned and node.motion.fault is None
    assert node.odom_pub.publish.call_args.args[0].pose.pose.position.x == 200.


def test_fresh_map_starts_at_first_footprint_and_keeps_measured_displacement():
    node = adapter()
    node.alignment_source = 'local_mapping_origin'
    msg = measured_odom()
    msg.pose.pose.position.y = -0.2
    msg.pose.pose.position.z = -0.4
    msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = np.sqrt(0.5)
    SensorAdapter.odometry(node, msg)
    start = node.odom_pub.publish.call_args.args[0].pose.pose
    assert (start.position.x, start.position.y, start.position.z) == pytest.approx((0., 0., 0.))
    assert start.orientation.z == pytest.approx(0.)
    assert node.local_odom_pub.publish.call_args.args[0].pose.pose.position.x == 100.

    msg.header.stamp.nanosec = 20_000_000
    msg.pose.pose.position.y += 0.4
    msg.pose.pose.position.z += 0.1
    SensorAdapter.odometry(node, msg)
    later = node.odom_pub.publish.call_args.args[0].pose.pose.position
    assert (later.x, later.y, later.z) == pytest.approx((0.4, 0., 0.1))


@pytest.mark.parametrize('motion,inertial', [(True, False), (False, True)])
def test_explicitly_enabled_legacy_gates_still_work(motion, inertial):
    node = adapter(motion, inertial)
    SensorAdapter.odometry(node, measured_odom())
    assert not node.aligned and node.counts['rejected_odometry'] == 1
    node.odom_pub.publish.assert_not_called()


def test_disabled_motion_gates_do_not_bypass_source_timestamp_validation():
    node = adapter()
    node.valid_stamp = lambda stamp: False
    SensorAdapter.odometry(node, measured_odom())
    assert node.counts['rejected_odometry'] == 1
    node.odom_pub.publish.assert_not_called()


def test_real_profile_disables_both_lio_gates():
    root = Path(__file__).resolve().parents[3]
    profile = yaml.safe_load((root/'config/mid360.yaml').read_text())
    assert profile['require_lio_motion_check'] is False
    assert profile['require_inertial_rotation_check'] is False
