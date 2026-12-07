#!/usr/bin/env python3
"""Exercise the real ROS Twist adapter in isolated ROS_DOMAIN_ID=48.

Run from the workspace after sourcing env.sh:
    ROS_DOMAIN_ID=48 python3 runtime/verify_twist_output.py

Only synthetic Odometry, XYZ PointCloud2 and internal ChassisCmd messages are
published. The exact production output topic is tested, but no planner, lidar
driver, serial bridge, or physical controller is started.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_TOPIC = '/red_standard_robot1/cmd_vel'
OUTPUT_TYPE = 'geometry_msgs/msg/Twist'
INPUT_PREFIX = '/verify_twist_output'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=ROOT/'verification/2026-12-04')
    args = parser.parse_args()
    # Check before importing/initializing ROS or creating any publisher.
    if os.environ.get('ROS_DOMAIN_ID') != '48':
        parser.error('ROS_DOMAIN_ID must be exactly 48; no velocity is published in other domains')

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import (qos_profile_sensor_data, ReliabilityPolicy,
                          DurabilityPolicy, HistoryPolicy)
    from rmoss_interfaces.msg import ChassisCmd
    from sensor_msgs.msg import PointCloud2, PointField

    args.output_dir.mkdir(parents=True, exist_ok=True)
    report_path = args.output_dir/'twist_output.json'
    log_path = args.output_dir/'twist_output.log'
    log = log_path.open('w', buffering=1)
    report = dict(
        passed=False, ros_domain_id=48, started_utc=datetime.now(timezone.utc).isoformat(),
        synthetic_inputs=True, physical_hardware_tested=False,
        lidar_driver_started=False, serial_started=False, controller_started=False,
        planner_started=False, adapter=str(ROOT/'app/communication/twist_output.py'),
        input_topics=dict(command=INPUT_PREFIX+'/chassis_cmd',
                          odometry=INPUT_PREFIX+'/odometry', points=INPUT_PREFIX+'/points'),
        output_topic=OUTPUT_TOPIC, output_type=OUTPUT_TYPE,
        subscriber_qos='SensorDataQoS: BEST_EFFORT / VOLATILE / KEEP_LAST / depth=5',
        checks={},
    )
    child = None
    node = None
    received = []
    unexpected_components = []
    shutdown_started = None
    sample_count_before_shutdown = None

    def event(name, **values):
        log.write(json.dumps(dict(event=name, monotonic=time.monotonic(), **values))+'\n')

    def check(name, passed, **evidence):
        report['checks'][name] = dict(passed=bool(passed), **evidence)
        event(name, passed=bool(passed), **evidence)
        if not passed:
            raise AssertionError(name+': '+json.dumps(evidence))

    def values(message):
        return (message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z)

    def is_zero(vector):
        return all(math.isfinite(value) and abs(value) <= 1.e-9 for value in vector)

    def equals(vector, expected):
        wanted = (linear_sign*expected[0], linear_sign*expected[1], 0., 0., 0., expected[2])
        return all(math.isfinite(actual) and abs(actual-target) <= 1.e-6
                   for actual, target in zip(vector, wanted))

    try:
        configuration = yaml.safe_load((ROOT/'config/robot_io.yaml').read_text())
        linear_sign = configuration.get('command_linear_sign', 1)
        check('receiver_axis_convention', type(linear_sign) is int and linear_sign in (-1,1),
              linear_sign=linear_sign)
        command_timeout = float(configuration['command_timeout'])
        sensor_timeout = float(configuration['sensor_timeout'])
        report['configuration'] = dict(path=str(ROOT/'config/robot_io.yaml'),
            command_topic=configuration.get('command_topic'),
            command_type=configuration.get('command_type'),
            command_timeout=command_timeout, sensor_timeout=sensor_timeout,
            publish_rate=float(configuration['command_rate_hz']))
        report['configuration']['linear_sign'] = linear_sign
        check('configured_topic', configuration.get('command_topic') == OUTPUT_TOPIC,
              configured=configuration.get('command_topic'), expected=OUTPUT_TOPIC)
        if 'command_type' in configuration:
            check('configured_type', configuration['command_type'] == OUTPUT_TYPE,
                  configured=configuration['command_type'], expected=OUTPUT_TYPE)
        check('configured_watchdogs', command_timeout == .25 and sensor_timeout == .35,
              command_timeout=command_timeout, sensor_timeout=sensor_timeout)

        rclpy.init()
        node = rclpy.create_node('verify_twist_output_contract')
        command_pub = node.create_publisher(ChassisCmd, report['input_topics']['command'], 10)
        odom_pub = node.create_publisher(Odometry, report['input_topics']['odometry'], 10)
        points_pub = node.create_publisher(PointCloud2, report['input_topics']['points'], qos_profile_sensor_data)

        def receive(message):
            vector = values(message)
            received.append((time.monotonic(), vector))
            if any(not math.isfinite(vector[index]) or abs(vector[index]) > 1.e-9
                   for index in (2, 3, 4)):
                unexpected_components.append(vector)

        subscription = node.create_subscription(Twist, OUTPUT_TOPIC, receive, qos_profile_sensor_data)
        report['subscriber_qos_actual'] = dict(
            reliability=subscription.qos_profile.reliability.name,
            durability=subscription.qos_profile.durability.name,
            history=subscription.qos_profile.history.name,
            depth=subscription.qos_profile.depth)
        cli = [sys.executable, '-u', report['adapter'],
               '--input-topic', report['input_topics']['command'],
               '--output-topic', OUTPUT_TOPIC,
               '--linear-sign', str(linear_sign),
               '--odom-topic', report['input_topics']['odometry'],
               '--points-topic', report['input_topics']['points'],
               '--timeout', str(command_timeout), '--sensor-timeout', str(sensor_timeout),
               '--publish-rate', str(report['configuration']['publish_rate'])]
        report['adapter_command'] = cli
        child = subprocess.Popen(cli, cwd=ROOT, env=os.environ.copy(), stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        event('adapter_started', pid=child.pid, command=cli)
        next_odom = next_points = next_command = 0.

        def publish_odom():
            message = Odometry()
            message.header.stamp = node.get_clock().now().to_msg()
            message.header.frame_id, message.child_frame_id = 'map', 'base_footprint'
            message.pose.pose.position.x = 1.25
            message.pose.pose.position.y = -.5
            message.pose.pose.orientation.w = 1.
            message.twist.twist.linear.x = .1
            odom_pub.publish(message)

        def publish_points():
            message = PointCloud2()
            message.header.stamp = node.get_clock().now().to_msg()
            message.header.frame_id = 'neupan_sensor'
            message.height, message.width = 1, 3
            message.fields = [PointField(name=name, offset=4*index,
                datatype=PointField.FLOAT32, count=1) for index, name in enumerate(('x', 'y', 'z'))]
            message.is_bigendian, message.is_dense = False, True
            message.point_step, message.row_step = 12, 36
            message.data = struct.pack('<9f', 1., 0., .1, 1.5, -.3, .2, 2., .4, .1)
            points_pub.publish(message)

        def drive(seconds, command=None, odometry=True, points=True, allow_exit=False):
            nonlocal next_odom, next_points, next_command
            started = time.monotonic()
            while time.monotonic()-started < seconds:
                now = time.monotonic()
                if child.poll() is not None and not allow_exit:
                    raise RuntimeError('Real adapter exited unexpectedly: '+str(child.returncode))
                if odometry and now >= next_odom:
                    publish_odom()
                    next_odom = now+1./30.
                if points and now >= next_points:
                    publish_points()
                    next_points = now+1./20.
                if command is not None and now >= next_command:
                    message = ChassisCmd()
                    message.type = ChassisCmd.VELOCITY
                    message.twist.linear.x, message.twist.linear.y, message.twist.angular.z = command
                    command_pub.publish(message)
                    next_command = now+1./25.
                rclpy.spin_once(node, timeout_sec=.005)
            return started

        def window(started, grace=0.):
            return [vector for stamp, vector in received if stamp >= started+grace]

        def expect_motion(name, command, seconds=.32):
            started = drive(seconds, command)
            samples = window(started, .1)
            matching = sum(equals(vector, command) for vector in samples)
            check(name, len(samples) >= 3 and matching == len(samples),
                  commanded_xyz_yaw=list(command), sample_count=len(samples), matching_samples=matching,
                  first_observed=list(samples[0]) if samples else None)

        deadline = time.monotonic()+12.
        while (node.count_publishers(OUTPUT_TOPIC) != 1 or
               command_pub.get_subscription_count() != 1 or
               odom_pub.get_subscription_count() != 1 or
               points_pub.get_subscription_count() != 1 or not received):
            drive(.05, odometry=False, points=False)
            if time.monotonic() > deadline:
                raise TimeoutError('DDS discovery or SensorDataQoS output reception failed')
        publishers = node.get_publishers_info_by_topic(OUTPUT_TOPIC)
        endpoint = publishers[0]
        output_qos = endpoint.qos_profile
        report['publisher_qos'] = dict(reliability=output_qos.reliability.name,
            durability=output_qos.durability.name, history=output_qos.history.name,
            depth=output_qos.depth)
        check('ros_graph_output_contract', endpoint.topic_type == OUTPUT_TYPE and
              endpoint.node_name == 'neupan_twist_output',
              topic=OUTPUT_TOPIC, topic_type=endpoint.topic_type, node=endpoint.node_name,
              publishers=len(publishers))
        # Keep exercising behavior even while an in-progress adapter revision
        # has the wrong QoS; the aggregate verdict still fails at the end.
        # Some Humble RMW implementations do not expose history/depth via
        # endpoint discovery (UNKNOWN/0). Record that limitation explicitly;
        # the real adapter's final report must also declare KEEP_LAST depth 1.
        qos_ok = (output_qos.reliability == ReliabilityPolicy.RELIABLE and
                  output_qos.durability == DurabilityPolicy.VOLATILE and
                  output_qos.history in (HistoryPolicy.KEEP_LAST, HistoryPolicy.UNKNOWN) and
                  output_qos.depth in (0, 1))
        report['checks']['publisher_qos'] = dict(passed=qos_ok, observed=report['publisher_qos'],
            history_depth_discovery_available=output_qos.history != HistoryPolicy.UNKNOWN)
        event('publisher_qos', passed=qos_ok, observed=report['publisher_qos'])

        started = drive(.25, (.3, -.2, .4), odometry=False, points=False)
        initial = window(started, .05)
        check('missing_sensors_zero', len(initial) >= 3 and all(map(is_zero, initial)),
              samples=len(initial))
        drive(.3)
        for name, command in [
            ('positive_x', (.7, 0., 0.)), ('negative_x', (-.6, 0., 0.)),
            ('positive_y', (0., .5, 0.)), ('negative_y', (0., -.4, 0.)),
            ('positive_yaw', (0., 0., .8)), ('negative_yaw', (0., 0., -.9)),
            ('combined_planar', (.3, -.2, .4)),
        ]:
            expect_motion(name, command)

        command = (.3, -.2, .4)
        for stopped_sensor in ('odometry', 'points'):
            expect_motion(stopped_sensor+'_before_stop', command, .25)
            started = drive(sensor_timeout+.28, command,
                odometry=stopped_sensor != 'odometry', points=stopped_sensor != 'points')
            samples = window(started, sensor_timeout+.08)
            check(stopped_sensor+'_stopped_commands_continue_zero',
                  len(samples) >= 3 and all(map(is_zero, samples)), samples=len(samples),
                  command_stream_continued=True, sensor_timeout=sensor_timeout,
                  examined_after_seconds=sensor_timeout+.08)
            # Stop commands while the failed stream is still absent, then resume
            # sensors alone. A cached command may not revive the output.
            drive(.04, odometry=stopped_sensor != 'odometry', points=stopped_sensor != 'points')
            started = drive(.18)
            samples = window(started, .03)
            check(stopped_sensor+'_recovery_requires_new_command',
                  len(samples) >= 3 and all(map(is_zero, samples)), samples=len(samples),
                  new_command_published=False, sensor_recovery_seconds=.18)
            expect_motion(stopped_sensor+'_fresh_command_resumes', command)

        started = drive(command_timeout+.3)
        samples = window(started, command_timeout+.08)
        check('command_stream_stopped_zero', len(samples) >= 3 and all(map(is_zero, samples)),
              samples=len(samples), sensors_continued=True, command_timeout=command_timeout,
              examined_after_seconds=command_timeout+.08)
        expect_motion('motion_before_sigint', command)
        steady_stamps = [stamp for stamp, _ in received if stamp >= received[0][0]+.3]
        elapsed = steady_stamps[-1]-steady_stamps[0]
        measured_rate = (len(steady_stamps)-1)/elapsed
        configured_rate = report['configuration']['publish_rate']
        check('configured_publication_rate', abs(measured_rate-configured_rate) <= configured_rate*.1,
              configured_hz=configured_rate, measured_hz=measured_rate,
              observed_seconds=elapsed, samples=len(steady_stamps))
        sample_count_before_shutdown = len(received)
        shutdown_started = time.monotonic()
        os.killpg(child.pid, signal.SIGINT)
        drive(.5, allow_exit=True)
        child.wait(timeout=3.)
        shutdown_samples = received[sample_count_before_shutdown:]
        check('sigint_final_zero', bool(shutdown_samples) and is_zero(shutdown_samples[-1][1]),
              received_after_sigint=len(shutdown_samples), exit_code=child.returncode,
              final_twist=list(shutdown_samples[-1][1]) if shutdown_samples else None)
        check('unused_twist_components_zero', not unexpected_components,
              total_samples=len(received), nonzero_z_roll_pitch=len(unexpected_components))
        report['passed'] = all(result['passed'] for result in report['checks'].values())
    except Exception as error:
        report['error'] = type(error).__name__+': '+str(error)
        event('verification_failed', error=report['error'])
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        if child is not None:
            report['adapter_exit_code'] = child.returncode
        report['received_samples'] = len(received)
        report['all_observed_unused_twist_components_zero'] = not unexpected_components
        report['finished_utc'] = datetime.now(timezone.utc).isoformat()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        log.flush()
        # The child emits a machine-readable final summary; preserve its real
        # values instead of simulating adapter internals in this verifier.
        for line in log_path.read_text().splitlines():
            try:
                record = json.loads(line)
            except (ValueError, TypeError):
                continue
            if isinstance(record, dict) and 'serial_opened' in record:
                report['adapter_summary'] = record
        if report.get('adapter_summary', {}).get('serial_opened'):
            report['passed'] = False
            report['error'] = 'Adapter unexpectedly reported serial_opened=true'
        summary = report.get('adapter_summary', {})
        declared_qos_ok = summary.get('qos') == 'reliable/volatile/keep_last:1'
        report['checks']['adapter_declared_qos'] = dict(passed=declared_qos_ok,
            declared=summary.get('qos'),
            note='RMW may omit history/depth from graph; real adapter runtime declaration is recorded')
        report['passed'] = report['passed'] and declared_qos_ok
        event('verification_finished', passed=report['passed'], received_samples=len(received))
        log.close()
        report_path.write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
