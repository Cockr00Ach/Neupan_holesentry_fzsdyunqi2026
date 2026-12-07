#!/usr/bin/env python3
"""Read-only frame investigation; no publishers, device IO or control startup.

Robot.self_yaw/self_pitch are retained verbatim: their units/zero axes must be
confirmed. Headerless feedback is marked as receipt-time only.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--robot-topic', default='/serial_driver/robot')
    parser.add_argument('--joint-topic', default='/red_standard_robot1/serial/gimbal_joint_state')
    parser.add_argument('--mcu-imu-topic', default='/red_standard_robot1/serial/imu')
    args = parser.parse_args()
    if not 0 < args.seconds <= 600:
        parser.error('--seconds must be within (0,600]')
    out = args.out or ROOT/'verification'/('frame_capture_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    out.mkdir(parents=True, exist_ok=False)
    counts = Counter()
    topics = [
        ('/sensors/mid360/livox/imu', Imu),
        ('/sensors/mid360/aft_mapped_to_init', Odometry),
        ('/robot/odometry', Odometry),
        ('/robot/sensors/status', String),
        ('/neupan_status', String),
        ('/robot/lidar/points', PointCloud2),
        ('/red_standard_robot1/cmd_vel', Twist),
        (args.joint_topic, JointState), (args.mcu_imu_topic, Imu),
    ]
    try:
        from vision_interfaces.msg import Robot
        topics.append((args.robot_topic, Robot))
    except ImportError:
        print('vision_interfaces/Robot unavailable; other subscriptions remain active.')
    rclpy.init()
    node = rclpy.create_node('frame_alignment_readonly')
    began = time.monotonic()
    stream = (out/'samples.jsonl').open('w')
    def receive(message, topic):
        counts[topic] += 1
        if isinstance(message, PointCloud2):
            value = {'header': message_to_ordereddict(message.header),
                     'point_count': message.width*message.height}
        else:
            value = message_to_ordereddict(message)
        row = {'topic': topic, 'receipt_wall': time.time(),
               'receipt_ros': node.get_clock().now().nanoseconds*1e-9,
               'elapsed_monotonic': time.monotonic()-began,
               'has_source_header': hasattr(message, 'header'), 'message': value}
        stream.write(json.dumps(row, allow_nan=True)+'\n')
    for topic, kind in topics:
        node.create_subscription(kind, topic, lambda msg, name=topic: receive(msg, name), qos_profile_sensor_data)
    print('Read-only subscriptions active; no control messages will be sent.', flush=True)
    try:
        while rclpy.ok() and time.monotonic()-began < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        summary = {'read_only': True, 'control_publishers': 0,
                   'duration_seconds': time.monotonic()-began,
                   'requested_topics': [topic for topic, _ in topics],
                   'received_counts': dict(counts),
                   'missing_topics': [topic for topic, _ in topics if not counts[topic]],
                   'note': 'Missing topics do not establish which MCU protocol is deployed; headerless feedback cannot be scan-time aligned from receipt time alone.'}
        (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        print(json.dumps(summary, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
