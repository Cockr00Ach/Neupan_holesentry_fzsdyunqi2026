#!/usr/bin/env python3
"""Synthetic native MID360 -> Point-LIO -> NeuPAN test, ROS domain 45 only.

Run after ./setup.sh --robot:
  source env.sh
  ROS_DOMAIN_ID=45 python3 runtime/verify_mid360_pipeline.py

No SDK driver, serial port, simulated chassis or physical hardware is opened.
Odometry is produced by the compiled Point-LIO executable, never by this test.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rmoss_interfaces.msg import ChassisCmd
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Empty, String
import yaml

from processes import living, process
from sensor_config import load_profile

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / 'verification/mid360_pipeline.json'
LOG = ROOT / 'verification/mid360_pipeline.log'
NATIVE = '/sensors/mid360'
PREVIEW = '/fzsd2027_sentry/preview/cmd_vel'


def rotation_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def synthetic_scene(profile, native_fov=True):
    joint = next(j for j in ET.parse(profile['mount_urdf']).getroot().findall('joint')
                 if j.find('child').get('link') == 'front_mid360')
    origin = joint.find('origin')
    mount_t = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    mount_r = rotation_rpy(*np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
    params = yaml.safe_load(Path(profile['point_lio_config']).read_text())['/**']['ros__parameters']
    imu_r_lidar = np.asarray(params['mapping']['extrinsic_R']).reshape(3, 3)
    # R_BI = R_BL R_IL^T, because p_I = R_IL p_L + t_IL.
    base_r_imu = mount_r @ imu_r_lidar.T
    raw_acc_g = base_r_imu.T @ np.array([0., 0., 1.])
    axis = np.linspace(-5., 5., 71)
    floor = np.array([[x, y, 0.] for x in axis for y in axis])
    ceiling = floor.copy(); ceiling[:, 2] = 3.
    walls = np.array([[side, a, z] for side in (-5., 5.) for a in axis for z in np.linspace(0., 3., 41)] +
                     [[a, side, z] for side in (-5., 5.) for a in axis for z in np.linspace(0., 3., 41)])
    base_points = np.vstack((floor, ceiling, walls))
    lidar_points = (base_points - mount_t) @ mount_r
    distance = np.linalg.norm(lidar_points, axis=1)
    keep = (distance > .65) & (distance < 11.)
    if native_fov:
        elevation = np.degrees(np.arctan2(lidar_points[:, 2], np.linalg.norm(lidar_points[:, :2], axis=1)))
        keep &= (elevation >= -7.) & (elevation <= 52.)
    lidar_points = lidar_points[keep]
    ground = np.abs(base_points[keep, 2]) < 1.e-8
    # A fixed permutation spreads each accepted fourth point over all surfaces.
    rng = np.random.default_rng(20261202)
    order = rng.permutation(len(lidar_points))
    lidar_points, ground = lidar_points[order], ground[order]
    if len(lidar_points) > 6500:
        lidar_points, ground = lidar_points[:6500], ground[:6500]
    if len(lidar_points) < 1500:
        raise RuntimeError('synthetic native FOV produced fewer than 1500 points')
    count = len(lidar_points)
    offsets = np.linspace(0, 19_000_000, count).astype(np.uint32)
    custom = CustomMsg(); custom.header.frame_id = 'front_mid360'; custom.point_num = count; custom.lidar_id = 1
    custom.points = [CustomPoint(offset_time=int(offsets[i]), x=float(p[0]), y=float(p[1]), z=float(p[2]),
                                 reflectivity=100, tag=0x10, line=i % 4) for i, p in enumerate(lidar_points)]
    dtype = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'tag', 'line', 'timestamp'],
                      'formats': ['<f4', '<f4', '<f4', '<f4', 'u1', 'u1', '<f8'],
                      'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 26})
    packed = np.zeros(count, dtype=dtype)
    for i, name in enumerate(('x', 'y', 'z')): packed[name] = lidar_points[:, i]
    packed['intensity'] = 100.; packed['tag'] = 0x10; packed['line'] = np.arange(count) % 4
    packed['timestamp'] = offsets
    cloud = PointCloud2(); cloud.header.frame_id = 'front_mid360'; cloud.height = 1; cloud.width = count
    cloud.point_step = 26; cloud.row_step = count*26; cloud.is_dense = True; cloud.data = packed.tobytes()
    cloud.fields = [PointField(name=name, offset=offset, datatype=kind, count=1) for name, offset, kind in
                    [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('tag', 16, 2), ('line', 17, 2), ('timestamp', 18, 8)]]
    imu = Imu(); imu.header.frame_id = 'mid360_imu'; imu.orientation_covariance[0] = -1.
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, raw_acc_g)
    return custom, cloud, imu, dict(points_per_cloud=count, ground_points_per_cloud=int(ground.sum()),
                                   native_fov_degrees=[-7., 52.] if native_fov else None,
                                   raw_acceleration_g=raw_acc_g.tolist(), mount_xyz=mount_t.tolist(),
                                   mount_rpy=origin.get('rpy'), static_room_metres=[10., 10., 3.], random_seed=20261202), np.flatnonzero(ground)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cloud-hz', type=int, choices=(20, 50), default=20)
    parser.add_argument('--initialization-timeout', type=float, default=65.)
    parser.add_argument('--no-native-fov', action='store_true')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '45':
        parser.error('synthetic test requires ROS_DOMAIN_ID=45')
    if any(living(kind) for kind in ('robot', 'sim', 'sensors')):
        parser.error('this project has active services; test will not stop or reuse them')
    REPORT.parent.mkdir(exist_ok=True)
    report = dict(passed=False, synthetic_inputs=True, physical_hardware_tested=False,
                  serial_started=False, sdk_driver_started=False, gazebo_started=False,
                  ros_domain_id=45, native_odometry_injected=False, requested_cloud_hz=args.cloud_hz,
                  requested_imu_hz=200, stage='startup')
    profile = load_profile(ROOT/'config/mid360.yaml')
    custom, pointcloud, imu, scene, ground_indices = synthetic_scene(profile, not args.no_native_fov)
    report['synthetic_scene'] = scene
    report['config_sha256'] = {str(Path(profile[key]).relative_to(ROOT)): hashlib.sha256(Path(profile[key]).read_bytes()).hexdigest()
                               for key in ('point_lio_config', 'mount_urdf')}
    rclpy.init(); node = rclpy.create_node('fzsd2027_native_mid360_pipeline_verification')
    pubs = {'custom': node.create_publisher(CustomMsg, NATIVE+'/livox/lidar', 10),
            'cloud': node.create_publisher(PointCloud2, NATIVE+'/livox/lidar/pointcloud', 10),
            'imu': node.create_publisher(Imu, NATIVE+'/livox/imu', 50)}
    goal = node.create_publisher(PoseStamped, '/goal_pose', 10)
    cancel = node.create_publisher(Empty, '/fzsd2027_sentry/cancel', 10)
    preview = []; internal = []; native = []; adapted = []; cloud_events = []; known_history = []
    statuses = {}; sensor_status = {}; latest_grid = {}; invalid_native = []
    latest_odom = {}; cloud_sample = {}

    def odom_values(message):
        p, q, t = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
        return [p.x, p.y, p.z, q.x, q.y, q.z, q.w, t.linear.x, t.linear.y, t.linear.z,
                t.angular.x, t.angular.y, t.angular.z]

    def native_callback(message):
        values = odom_values(message)
        if (not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values[3:7])-1.) > 1.e-3 or
                message.header.frame_id != 'camera_init' or message.child_frame_id != 'body'):
            invalid_native.append(values)
        native.append((time.monotonic(), values))

    def adapted_callback(message):
        values = odom_values(message)
        adapted.append((time.monotonic(), values)); latest_odom['values'] = values

    def grid_callback(message):
        known = int(np.count_nonzero(np.asarray(message.data, dtype=np.int8) >= 0))
        known_history.append((time.monotonic(), known)); latest_grid['message'] = message

    def cloud_callback(message):
        cloud_events.append((time.monotonic(), message.width*message.height))
        if message.point_step == 12 and message.width and not cloud_sample:
            xyz = np.frombuffer(message.data, dtype='<f4').reshape(-1, 3)
            cloud_sample['z_quantiles'] = np.quantile(xyz[:, 2], [0., .1, .5, .9, 1.]).tolist()
            cloud_sample['point_count_matches_raw'] = bool(len(xyz) == custom.point_num)
            if cloud_sample['point_count_matches_raw'] and len(ground_indices):
                error = np.abs(xyz[ground_indices, 2]+float(profile['cloud_height']))
                cloud_sample['ground_absolute_error_p95_m'] = float(np.quantile(error, .95))
                cloud_sample['ground_absolute_error_max_m'] = float(np.max(error))

    node.create_subscription(Odometry, NATIVE+'/aft_mapped_to_init', native_callback, 20)
    node.create_subscription(Odometry, '/robot/odometry', adapted_callback, 20)
    node.create_subscription(PointCloud2, '/robot/lidar/points', cloud_callback, qos_profile_sensor_data)
    node.create_subscription(Twist, PREVIEW, lambda m: preview.append((time.monotonic(), [m.linear.x, m.linear.y, m.angular.z])), 20)
    node.create_subscription(ChassisCmd, '/fzsd2027_sentry/chassis_cmd', lambda m: internal.append((time.monotonic(), [m.twist.linear.x, m.twist.linear.y, m.twist.angular.z])), 20)
    node.create_subscription(String, '/neupan_status', lambda m: statuses.update(json.loads(m.data)), 10)
    node.create_subscription(String, '/robot/sensors/status', lambda m: sensor_status.update(json.loads(m.data)), 10)
    node.create_subscription(OccupancyGrid, '/neupan_map', grid_callback,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log = LOG.open('w'); child = None; paused_bridge = None
    next_imu = next_cloud = 0.; sent = dict(custom=0, cloud=0, imu=0)
    started = time.monotonic()

    def event(name, **values):
        item = dict(event=name, elapsed=round(time.monotonic()-started, 3), **values)
        text = json.dumps(item); print(text, flush=True); print(text, file=log, flush=True)

    def spin(seconds, inputs=True):
        nonlocal next_imu, next_cloud
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            wall = time.monotonic()
            if child is not None and child.poll() is not None:
                raise RuntimeError(f'robot entry exited ({child.returncode}); see {LOG}')
            if inputs:
                if wall >= next_imu:
                    imu.header.stamp = node.get_clock().now().to_msg(); pubs['imu'].publish(imu)
                    sent['imu'] += 1; next_imu = max(next_imu+.005, wall)
                if wall >= next_cloud:
                    stamp = node.get_clock().now(); custom.header.stamp = stamp.to_msg(); custom.timebase = stamp.nanoseconds
                    pointcloud.header.stamp = stamp.to_msg()
                    pubs['custom'].publish(custom); pubs['cloud'].publish(pointcloud)
                    sent['custom'] += 1; sent['cloud'] += 1
                    next_cloud = max(next_cloud+1./args.cloud_hz, wall)
            rclpy.spin_once(node, timeout_sec=.001)

    def wait_for(predicate, seconds, message, inputs=True):
        deadline = time.monotonic()+seconds
        while not predicate():
            spin(.05, inputs=inputs)
            if time.monotonic() > deadline: raise RuntimeError(message)

    def speed(item): return math.hypot(item[1][0], item[1][1])

    def send_goal():
        grid = latest_grid['message']; pose = latest_odom['values']
        rows, cols = np.where(np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width) == 0)
        xy = np.column_stack([grid.info.origin.position.x+(cols+.5)*grid.info.resolution,
                              grid.info.origin.position.y+(rows+.5)*grid.info.resolution])
        distances = np.linalg.norm(xy-np.asarray(pose[:2]), axis=1)
        candidates = xy[(distances >= .5) & (distances <= 1.1)]
        if not len(candidates): raise RuntimeError('no nearby measured-free goal cell in the generated map')
        # With -45deg roll, near ground is visible toward +Y. The target cell
        # must be observed free; unknown gaps between floor endpoints remain
        # unknown, and are not silently filled merely to satisfy this test.
        desired = np.asarray(pose[:2])+[0., .8]
        target = candidates[np.argmin(np.linalg.norm(candidates-desired, axis=1))]
        message = PoseStamped(); message.header.stamp = node.get_clock().now().to_msg(); message.header.frame_id = 'map'
        message.pose.position.x, message.pose.position.y = map(float, target); message.pose.orientation.w = 1.
        goal.publish(message); return target.tolist()

    try:
        for topic in (NATIVE+'/aft_mapped_to_init', '/robot/odometry'):
            if node.get_publishers_info_by_topic(topic):
                raise RuntimeError('domain 45 has an existing odometry publisher; refusing to mix pipelines')
        command = ['bash', str(ROOT/'run_robot.sh'), '--with-mid360', '--no-lidar-driver', '--mapping', '--dry-run',
                   '--port', '8093', '--mapping-output', str(ROOT/'verification/mock_mid360/map')]
        report['command'] = command
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        event('started', child_pid=child.pid, **scene)
        report['stage'] = 'native_lio_initialization'
        wait_for(lambda: len(native) >= 8 and len(adapted) >= 8 and len(cloud_events) >= 8 and
                 known_history and known_history[-1][1] >= 100 and statuses,
                 args.initialization_timeout, 'native Point-LIO/adapter/map pipeline did not initialize')
        if invalid_native: raise RuntimeError('native Point-LIO emitted invalid pose, quaternion, twist or frames')
        # The first map publication can contain only one-hit occupied cells;
        # free ground needs repeated evidence and a subsequent map publication.
        spin(1.5)
        _, values = adapted[-1]
        qx, qy, qz, qw = values[3:7]
        roll = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
        pitch = math.asin(float(np.clip(2*(qw*qy-qz*qx), -1., 1.)))
        report['adapted_stationary_roll_pitch_degrees'] = list(map(math.degrees, (roll, pitch)))
        if max(abs(roll), abs(pitch)) > math.radians(5.):
            raise RuntimeError('native IMU initialization did not recover a horizontal chassis attitude')
        if (not cloud_sample.get('point_count_matches_raw') or
                cloud_sample.get('ground_absolute_error_p95_m', math.inf) > .03 or
                cloud_sample.get('ground_absolute_error_max_m', math.inf) > .06):
            raise RuntimeError('known synthetic floor did not transform to ground height in native-LIO pipeline')
        state = json.loads((ROOT/'run/robot.json').read_text())
        if state['ros_domain_id'] != 45 or not state['dry_run'] or state['mid360_started'] or not state['point_lio_started']:
            raise RuntimeError('robot entry did not stay in isolated synthetic native-LIO mode')
        report['stage'] = 'known_free_goal'
        target = send_goal(); sent_goal = time.monotonic()
        wait_for(lambda: any(t >= sent_goal and speed((t, v)) > .025 for t, v in preview), 10., 'planner did not produce nonzero isolated preview')
        spin(.35)
        with urllib.request.urlopen('http://127.0.0.1:8093/api/health', timeout=3) as response:
            health = json.load(response)
        if not health.get('ros'): raise RuntimeError('mapping web API has no ROS connection')
        maximum = max(map(speed, preview))
        if maximum > .60601: raise RuntimeError('preview exceeded commissioning speed cap')
        event('native_pipeline_ready', native_odometry=len(native), adapted_odometry=len(adapted),
              adapted_clouds=len(cloud_events), known_cells=known_history[-1][1], goal=target, max_speed=maximum)
        report['stage'] = 'sensor_outage'
        cut = time.monotonic(); internal_before = len(internal)
        spin(1.15, inputs=False)
        late = [(t, v) for t, v in preview if t >= cut+.55]
        if len(late) < 8 or any(max(map(abs, v)) > 1.e-7 for _, v in late):
            raise RuntimeError('preview failed to stay zero within .55 seconds of sensor outage')
        nonzero_after_cut = [t-cut for t, v in preview if t >= cut and max(map(abs, v)) > 1.e-7]
        if len(internal) <= internal_before+4: raise RuntimeError('planner did not remain alive and publishing during sensor outage')
        outage = dict(last_nonzero_delay_seconds=max(nonzero_after_cut, default=0.),
                      sustained_zero_frames=len(late), internal_commands_during_outage=len(internal)-internal_before,
                      tested_outage_seconds=1.15, allowed_zero_deadline_seconds=.55)
        event('outage_zero_verified', **outage)
        report['stage'] = 'fresh_sensor_recovery_without_cached_command'
        bridges = [p for p in living('robot') if 'neupan_ros2_bridge.py' in p['command'] and p['ppid'] == child.pid]
        if len(bridges) != 1: raise RuntimeError('cannot identify this test child bridge for cache-recovery verification')
        paused_bridge = bridges[0]; os.kill(paused_bridge['pid'], signal.SIGSTOP)
        resumed = time.monotonic(); prior_native = len(native); prior_clouds = len(cloud_events)
        spin(.9, inputs=True)
        recovery_preview = [(t, v) for t, v in preview if t >= resumed+.2]
        if len(native) <= prior_native+2 or len(cloud_events) <= prior_clouds+2:
            raise RuntimeError('native LIO and adapted clouds did not recover after restoring inputs')
        if len(recovery_preview) < 8 or any(max(map(abs, v)) > 1.e-7 for _, v in recovery_preview):
            raise RuntimeError('restored sensors replayed a cached command without a new planner command')
        current = process(paused_bridge['pid'])
        if current is None or current['started'] != paused_bridge['started']:
            raise RuntimeError('owned bridge identity changed during recovery test')
        os.kill(paused_bridge['pid'], signal.SIGCONT); paused_bridge = None
        fresh_command = time.monotonic()
        wait_for(lambda: any(t >= fresh_command and speed((t, v)) > .025 for t, v in preview),
                 6., 'preview did not resume after a fresh planner command')
        cancel.publish(Empty()); spin(.5)
        if not preview or max(map(abs, preview[-1][1])) > 1.e-7: raise RuntimeError('cancel failed to publish zero')
        report.update(passed=True, stage='complete', native_odometry_messages=len(native),
                      native_first=native[0][1], native_last=native[-1][1],
                      native_max_body_linear=max(math.sqrt(sum(v*v for v in values[7:10])) for _, values in native),
                      native_covariance='unspecified', adapted_odometry_messages=len(adapted),
                      adapted_last=adapted[-1][1], adapted_cloud_messages=len(cloud_events),
                      known_map_cells=known_history[-1][1], known_cell_observations=[x[1] for x in known_history],
                      preview_frames=len(preview), max_preview_linear=max(map(speed, preview)), goal=target,
                      last_preview=preview[-1][1], web_health=health, outage=outage,
                      no_cached_command_on_recovery=True, recovery_zero_frames=len(recovery_preview),
                      recovery_bridge_pause_test=True, sensor_status=sensor_status)
        event('passed', preview_frames=len(preview), known_map_cells=known_history[-1][1])
    except Exception as error:
        report['error'] = str(error); event('failed', stage=report['stage'], error=str(error))
    finally:
        if paused_bridge is not None:
            current = process(paused_bridge['pid'])
            if current and current['started'] == paused_bridge['started']:
                os.kill(paused_bridge['pid'], signal.SIGCONT)
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try: child.wait(timeout=12.)
            except subprocess.TimeoutExpired:
                child.terminate()
                try: child.wait(timeout=8.)
                except subprocess.TimeoutExpired: child.kill(); child.wait()
        report.update(elapsed_seconds=time.monotonic()-started, input_messages=sent,
                      observed_native_odometry=len(native), observed_adapted_odometry=len(adapted),
                      observed_adapted_clouds=len(cloud_events), observed_preview_frames=len(preview),
                      observed_known_cells=known_history[-1][1] if known_history else 0,
                      invalid_native_messages=len(invalid_native), final_sensor_status=sensor_status,
                      last_native=native[-1][1] if native else None,
                      last_adapted=adapted[-1][1] if adapted else None, first_adapted_cloud=cloud_sample,
                      child_exit_code=child.returncode if child is not None else None)
        for name in ('sensors', 'bridge', 'command_adapter', 'map_builder'):
            path = ROOT/f'run/robot/logs/{name}.log'
            if path.exists():
                print(f'\n--- {name} final 15 lines ---', file=log)
                print('\n'.join(path.read_text(errors='replace').splitlines()[-15:]), file=log)
        log.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        REPORT.write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
