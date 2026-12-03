#!/usr/bin/env python3
"""Offline MID360/LIO adapter contract check; no driver, serial or controller."""
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from fzsd_sentry_hardware.geometry import (
    decode_xyz, fixed_mount, inverse, lio_extrinsic, planar_transform,
    transform, yaw,
)

ROOT = Path(__file__).resolve().parents[1]


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '44':
        raise RuntimeError('Use ROS_DOMAIN_ID=44 for this isolated synthetic-input test')
    report = dict(passed=False, synthetic_inputs=True, physical_hardware_tested=False,
                  lidar_driver_started=False, serial_started=False, controller_started=False)
    output = ROOT/'verification/sensor_adapter.json'
    logs = (ROOT/'verification/sensor_adapter.log').open('w')
    rclpy.init()
    node = rclpy.create_node('verify_mid360_sensor_adapter')
    odom_pub = node.create_publisher(Odometry, '/sensors/mid360/aft_mapped_to_init', 20)
    cloud_pub = node.create_publisher(PointCloud2, '/sensors/mid360/livox/lidar/pointcloud', qos_profile_sensor_data)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    received = dict(map_odom=[], local_odom=[], clouds=[], status={}, static={})
    node.create_subscription(Odometry, '/robot/odometry', lambda m: received['map_odom'].append(m), 20)
    node.create_subscription(Odometry, '/robot/local_odometry', lambda m: received['local_odom'].append(m), 20)
    node.create_subscription(PointCloud2, '/robot/lidar/points', lambda m: received['clouds'].append(m), qos_profile_sensor_data)
    node.create_subscription(String, '/robot/sensors/status', lambda m: received['status'].update(json.loads(m.data)), 10)
    node.create_subscription(TFMessage, '/tf_static',
        lambda m: received['static'].update({t.child_frame_id: t for t in m.transforms}),
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    base_lidar = fixed_mount(ROOT/'config/robot_mid360.urdf', 'base_footprint', 'front_mid360')
    base_imu = base_lidar @ inverse(lio_extrinsic(ROOT/'config/point_lio_mid360.yaml'))
    base_pose = transform((2., -1., .08), Rotation.from_euler('xyz', [.12, -.08, .3]).as_quat())
    imu_pose = base_pose @ base_imu
    linear_base, angular_base = np.array([1., .2, 0.]), np.array([0., 0., .5])
    linear_imu = base_imu[:3, :3].T @ (linear_base+np.cross(angular_base, base_imu[:3, 3]))
    angular_imu = base_imu[:3, :3].T @ angular_base
    leveled_points = np.array([[2., -.8, 0.], [2., .8, 0.], [3., -.8, .25], [3., .8, .25]])
    level = planar_transform((0., 0., yaw(base_pose)))[:3, :3].T @ base_pose[:3, :3]
    base_points = np.vstack([leveled_points @ level, [0., 0., .2]])
    lidar_points = base_points @ base_lidar[:3, :3] - base_lidar[:3, 3] @ base_lidar[:3, :3]
    points = lidar_points.astype('<f4')
    valid_odom_stamps, valid_cloud_stamps = set(), set()
    last_cloud = 0.

    def key(stamp):
        return stamp.sec, stamp.nanosec

    def messages():
        now = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, 'camera_init', 'body'
        p = odom.pose.pose.position
        p.x, p.y, p.z = map(float, imu_pose[:3, 3])
        q = Rotation.from_matrix(imu_pose[:3, :3]).as_quat()
        ori = odom.pose.pose.orientation
        ori.x, ori.y, ori.z, ori.w = map(float, q)
        v, w = odom.twist.twist.linear, odom.twist.twist.angular
        v.x, v.y, v.z = map(float, linear_imu)
        w.x, w.y, w.z = map(float, angular_imu)
        cloud = PointCloud2()
        # Simulate a scan acquired 50 ms before delivery, so the test exercises
        # interpolation against measured poses, not artificial future motion.
        cloud.header.stamp = rclpy.time.Time(
            nanoseconds=node.get_clock().now().nanoseconds-50_000_000).to_msg()
        cloud.header.frame_id = 'front_mid360'
        cloud.height, cloud.width, cloud.point_step, cloud.row_step = 1, len(points), 12, len(points)*12
        cloud.fields = [PointField(name=name, offset=index*4, datatype=PointField.FLOAT32, count=1)
                        for index, name in enumerate(('x', 'y', 'z'))]
        cloud.is_dense, cloud.is_bigendian, cloud.data = True, False, points.tobytes()
        return odom, cloud

    def spin(seconds, inputs=True):
        nonlocal last_cloud
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if inputs:
                odom, cloud = messages()
                valid_odom_stamps.add(key(odom.header.stamp))
                odom_pub.publish(odom)
                if time.monotonic()-last_cloud > .08:
                    valid_cloud_stamps.add(key(cloud.header.stamp))
                    cloud_pub.publish(cloud)
                    last_cloud = time.monotonic()
            rclpy.spin_once(node, timeout_sec=.02)

    child = subprocess.Popen([
        'ros2', 'run', 'fzsd_sentry_hardware', 'sensor_adapter', '--ros-args',
        '-p', 'mount_urdf:='+str(ROOT/'config/robot_mid360.urdf'),
        '-p', 'point_lio_config:='+str(ROOT/'config/point_lio_mid360.yaml'),
        '-p', 'alignment_required:=true',
    ], stdout=logs, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic()+20.
        while len(received['local_odom']) < 4 or not received['status']:
            spin(.1)
            if child.poll() is not None:
                raise RuntimeError('adapter exited; see verification/sensor_adapter.log')
            if time.monotonic() > deadline:
                raise RuntimeError('adapter did not receive synthetic LIO')
        spin(.3)
        if received['map_odom'] or received['clouds'] or received['status'].get('aligned'):
            raise RuntimeError('existing-map inputs escaped the initialpose alignment gate')
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'  # zero stamp explicitly means latest local pose
        initial.pose.pose.position.x, initial.pose.pose.position.y = 10., 5.
        initial.pose.pose.orientation.z, initial.pose.pose.orientation.w = math.sin(1.1/2.), math.cos(1.1/2.)
        initial_pub.publish(initial)
        deadline = time.monotonic()+5.
        while not received['map_odom'] or not received['clouds']:
            spin(.1)
            if time.monotonic() > deadline:
                raise RuntimeError('initialpose did not enable measured navigation inputs')
        spin(.2)
        latest = received['map_odom'][-1]
        position = latest.pose.pose.position
        np.testing.assert_allclose([position.x, position.y], [10., 5.], atol=1.e-6)
        np.testing.assert_allclose(position.z,0.,atol=1.e-6)
        q = latest.pose.pose.orientation
        matrix = transform((position.x, position.y, position.z), (q.x, q.y, q.z, q.w))
        assert abs(yaw(matrix)-1.1) < 1.e-6
        velocity = latest.twist.twist
        np.testing.assert_allclose([velocity.linear.x, velocity.linear.y, velocity.linear.z], linear_base, atol=1.e-6)
        np.testing.assert_allclose([velocity.angular.x, velocity.angular.y, velocity.angular.z], angular_base, atol=1.e-6)
        cloud = received['clouds'][-1]
        np.testing.assert_allclose(decode_xyz(cloud), leveled_points-[0., 0., .506], atol=2.e-5)
        if latest.header.frame_id != 'map' or latest.child_frame_id != 'base_footprint' or cloud.header.frame_id != 'neupan_sensor':
            raise RuntimeError('incorrect output frames')
        mount = received['static'].get('front_mid360')
        if mount is None or mount.header.frame_id != 'base_footprint':
            raise RuntimeError('mount static TF unavailable')
        q = mount.transform.rotation
        roll = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[0]
        assert abs(roll+math.pi/4) < 1.e-9
        if 'mid360_imu' not in received['static']:
            raise RuntimeError('separate IMU origin static TF unavailable')
        # Drain in-flight good inputs, then prove invalid data is never restamped.
        spin(.35, inputs=False)
        before = len(received['map_odom']), len(received['clouds'])
        for _ in range(8):
            bad_odom, bad_cloud = messages()
            bad_odom.pose.pose.orientation.x = bad_odom.pose.pose.orientation.y = 0.
            bad_odom.pose.pose.orientation.z = bad_odom.pose.pose.orientation.w = 0.
            bad_cloud.header.stamp.sec = bad_cloud.header.stamp.nanosec = 0
            odom_pub.publish(bad_odom)
            cloud_pub.publish(bad_cloud)
            spin(.03, inputs=False)
        spin(1.3, inputs=False)
        after = len(received['map_odom']), len(received['clouds'])
        if before != after:
            raise RuntimeError('invalid inputs produced output samples')
        if not all(key(m.header.stamp) in valid_odom_stamps for m in received['map_odom']):
            raise RuntimeError('odometry timestamps were invented or replaced')
        if not all(key(m.header.stamp) in valid_cloud_stamps for m in received['clouds']):
            raise RuntimeError('cloud timestamps were invented or replaced')
        if received['status'].get('ready'):
            raise RuntimeError('status remained ready after measured inputs stopped')
        if received['status'].get('rejected_odometry', 0) < 8 or received['status'].get('rejected_clouds', 0) < 8:
            raise RuntimeError('invalid input rejection was not recorded')
        if received['status'].get('self_returns_removed', 0) < 1:
            raise RuntimeError('synthetic chassis return was not removed')
        report.update(passed=True, self_returns_filtered=True, alignment_gate_passed=True, initialpose_passed=True,
            mount_roll_degrees=math.degrees(roll), map_odometry_samples=len(received['map_odom']),
            navigation_cloud_samples=len(received['clouds']), source_timestamps_preserved=True,
            turning_twist_and_origin_passed=True, invalid_inputs_rejected=True,
            raw_lidar_unchanged=True, final_status=received['status'])
    except Exception as error:
        report['error'] = str(error)
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        logs.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        output.write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
