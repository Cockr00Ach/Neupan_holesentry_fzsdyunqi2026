#!/usr/bin/env python3
"""Read-only navigation demonstration recorder; never creates a ROS publisher."""
import argparse
import json
import math
import os
import signal
import time
from collections import Counter
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=95.)
    parser.add_argument('--wait-goal', type=float, default=90.)
    parser.add_argument('--out', type=Path, default=Path(__file__).resolve().parents[1]
                        / 'verification/2026-12-05/nav_demo')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('This demonstration recorder expects simulation domain 49')
    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('nav_demo_readonly_metrics')
    waiting_since = time.monotonic()
    began = None
    finished = False
    statuses = []
    poses = []
    paths = {}
    events = []
    status_latest = {}
    goals = []
    current_goal = None
    objects = json.loads((Path(__file__).resolve().parents[1]
                          / 'config/perception_test_objects.json').read_text())
    def footprint_separation(x, y, yaw, obj):
        # Signed separating-axis margin for the configured 0.6 x 0.5 m envelope.
        # Negative means envelope overlap, not proof of Gazebo contact.
        c, s = math.cos(yaw), math.sin(yaw)
        axes = np.asarray([[c, s], [-s, c], [1., 0.], [0., 1.]])
        delta = np.asarray(obj['position'][:2]) - [x, y]
        robot_axes = np.asarray([[c, s], [-s, c]])
        robot_radius = np.abs(axes @ robot_axes.T) @ np.asarray([.3, .25])
        object_radius = np.abs(axes) @ (np.asarray(obj['size'][:2])/2)
        return float(np.max(np.abs(axes @ delta)-robot_radius-object_radius))

    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def on_status(message):
        nonlocal began, current_goal
        try:
            status = json.loads(message.data)
        except (ValueError, TypeError):
            return
        status_latest.update(status)
        goal = status.get('goal')
        active = goal is not None and status.get('mode') in ('driving', 'reversing', 'arrived')
        if began is None:
            if not active:
                return
            began = time.monotonic()
            print('Active navigation goal received; recording actual motion.', flush=True)
        row = dict(status, elapsed_wall=time.monotonic() - began)
        statuses.append(row)
        if goal is not None and goal != current_goal:
            current_goal = goal
            goals.append({'elapsed_wall': row['elapsed_wall'], 'goal': goal})
            print('Observed goal: ' + json.dumps(goal), flush=True)
        event = status.get('event', '')
        if event and (not events or events[-1]['event'] != event):
            events.append({'elapsed_wall': row['elapsed_wall'], 'event': event,
                           'mode': status.get('mode')})

    def on_odometry(message):
        if began is None:
            return
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        v = message.twist.twist.linear
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        roll = math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
        pitch = math.asin(max(-1., min(1., 2 * (q.w*q.y - q.z*q.x))))
        if poses and stamp(message)-poses[-1]['sim_time'] < .02:
            return
        separations = {obj['name']: footprint_separation(p.x, p.y, yaw, obj)
                       for obj in objects if obj['classification'] not in ('floor', 'ceiling')}
        poses.append({'sim_time': stamp(message), 'elapsed_wall': time.monotonic()-began,
                      'x': p.x, 'y': p.y, 'z': p.z, 'yaw': yaw,
                      'roll': roll, 'pitch': pitch, 'footprint_separations_m': separations,
                      'twist_speed': math.hypot(v.x, v.y)})

    def on_path(message, name):
        if began is None:
            return
        # Keep actual path snapshots once per wall-clock second.
        rows = paths.setdefault(name, [])
        elapsed = time.monotonic() - began
        if rows and elapsed - rows[-1]['elapsed_wall'] < 1.:
            return
        rows.append({'elapsed_wall': elapsed, 'sim_time': stamp(message),
                     'points': [[p.pose.position.x, p.pose.position.y]
                                for p in message.poses]})

    node.create_subscription(String, '/neupan_status', on_status, 10)
    node.create_subscription(Odometry, '/red_standard_robot1/chassis_odometry_gt',
                             on_odometry, qos_profile_sensor_data)
    for topic in ('/neupan_global_path', '/neupan_plan', '/neupan_initial_path'):
        node.create_subscription(RosPath, topic,
                                 lambda message, name=topic: on_path(message, name), 10)

    def summary():
        distances = [float(s['min_dist']) for s in statuses
                     if isinstance(s.get('min_dist'), (int, float)) and math.isfinite(s['min_dist'])]
        length = sum(math.hypot(b['x']-a['x'], b['y']-a['y'])
                     for a, b in zip(poses, poses[1:]))
        derivative_speeds = []
        for a, b in zip(poses, poses[1:]):
            dt = b['sim_time']-a['sim_time']
            if dt > .005:
                derivative_speeds.append(math.hypot(b['x']-a['x'], b['y']-a['y'])/dt)
        final_distance = None
        if poses and current_goal:
            final_distance = math.hypot(poses[-1]['x']-current_goal[0],
                                        poses[-1]['y']-current_goal[1])
        def guard_delta(key):
            values = [s.get(key, 0) for s in statuses]
            return max(values, default=0)-min(values, default=0)
        return {'read_only': True, 'physical_hardware_tested': False,
                'ros_domain_id': 49, 'recording': not finished,
                'elapsed_wall_seconds': 0. if began is None else time.monotonic()-began,
                'status_frames': len(statuses), 'odometry_frames': len(poses),
                'goals': goals, 'mode_counts': dict(Counter(s.get('mode') for s in statuses)),
                'path_length_m': length,
                'peak_gt_twist_speed_m_s': max((p['twist_speed'] for p in poses), default=0.),
                'peak_pose_derivative_speed_m_s': max(derivative_speeds, default=0.),
                'peak_status_speed_m_s': max((s.get('measured_speed', 0.) for s in statuses), default=0.),
                'z_range_m': [min((p['z'] for p in poses), default=None),
                              max((p['z'] for p in poses), default=None)],
                'peak_abs_roll_rad': max((abs(p['roll']) for p in poses), default=0.),
                'peak_abs_pitch_rad': max((abs(p['pitch']) for p in poses), default=0.),
                'minimum_signed_footprint_axis_separation_m': {
                    obj['name']: min((p['footprint_separations_m'][obj['name']] for p in poses), default=None)
                    for obj in objects if obj['classification'] not in ('floor', 'ceiling')},
                'minimum_reported_clearance_m': min(distances, default=None),
                'final_goal_distance_m': final_distance,
                'map_guard_delta': guard_delta('map_guard_count'),
                'local_guard_delta': guard_delta('local_guard_interventions'),
                'events': events, 'last_status': status_latest,
                'notes': ['Reported min_dist is the planner clearance, not Gazebo contact evidence.',
                          'Pose and speeds are actual subscribed Gazebo ground truth.',
                          'Negative footprint SAT margin means 0.6x0.5m envelope overlap; it is not exact mesh contact.']}

    def save(full=False):
        (args.out/'metrics.json').write_text(json.dumps(clean(summary()), indent=2)+'\n')
        if full:
            for filename, value in [('status.json', statuses), ('poses.json', poses),
                                    ('paths.json', paths)]:
                (args.out/filename).write_text(json.dumps(clean(value))+'\n')

    def stop(_signum, _frame):
        nonlocal finished
        finished = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print('Read-only subscriptions ready; waiting for an active navigation goal.', flush=True)
    last_save = 0.
    try:
        while not finished:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if began is None and now-waiting_since > args.wait_goal:
                print('No active goal within waiting deadline.', flush=True)
                break
            if began is not None and now-began > args.duration:
                break
            if now-last_save > 2.:
                save()
                last_save = now
    finally:
        finished = True
        save(full=True)
        print(json.dumps(clean(summary()), indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
