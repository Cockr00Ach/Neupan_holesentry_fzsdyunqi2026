#!/usr/bin/env python3
"""Exercise the supplied subscriber using isolated ROS topics, never a serial port."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from rmoss_interfaces.msg import ChassisCmd


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='validation/2026-12-02/communication/isolated_roundtrip')
    parser.add_argument('--subscriber', help='path to a compiled read-only supplied subscriber')
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    source, target = '/neupan_comm_test/chassis_cmd', '/neupan_comm_test/cmd_vel'
    report = {'passed': False, 'serial_opened': False, 'synthetic_vectors': True,
              'input_topic': source, 'output_topic': target, 'checks': {}}
    processes = []
    rclpy.init()
    node = rclpy.create_node('neupan_communication_vector_test')
    publisher = node.create_publisher(ChassisCmd, source, 10)
    received = []
    node.create_subscription(Twist, target, lambda m: received.append(
        (time.monotonic(), (m.linear.x, m.linear.y, m.angular.z))), qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def equal(a, b):
        return all(math.isfinite(x) and abs(x-y) < 1e-8 for x, y in zip(a, b))

    def send(vector, kind=ChassisCmd.VELOCITY, seconds=.4):
        command = ChassisCmd()
        command.type = kind
        command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = vector
        started = time.monotonic()
        last = None
        while time.monotonic() - started < seconds:
            publisher.publish(command)
            last = time.monotonic()
            spin(.04)
        return last

    try:
        with output.with_suffix('.adapter.log').open('w') as adapter_log, \
                output.with_suffix('.subscriber.log').open('w') as subscriber_log:
            adapter = subprocess.Popen([sys.executable, str(directory/'velocity_preview.py'),
                '--input-topic', source, '--output-topic', target, '--seconds', '15'],
                stdout=adapter_log, stderr=subprocess.STDOUT)
            processes.append(adapter)
            subscriber = subprocess.Popen([str(Path(args.subscriber).resolve() if args.subscriber else directory/'build/subscribe_readonly'),
                '--seconds', '10', '--ros-args', '-r', '/red_standard_robot1/cmd_vel:='+target],
                stdout=subscriber_log, stderr=subprocess.STDOUT)
            processes.append(subscriber)
            deadline = time.monotonic() + 4.
            while publisher.get_subscription_count() < 1 or node.count_subscribers(target) < 3:
                spin(.02)
                if time.monotonic() > deadline:
                    raise RuntimeError('isolated adapter/subscriber discovery failed')
            vectors = [(.8, -.3, .2), (-.2, .6, -.4), (2.5, 0., 0.)]
            for index, vector in enumerate(vectors):
                send(vector)
                assert received and equal(received[-1][1], vector), ('velocity mismatch', vector)
                report['checks']['velocity_'+str(index+1)] = list(vector)
            for label, vector, kind in [('follow_rejected', (1., 2., .3), ChassisCmd.FOLLOW_GIMBAL),
                                        ('nan_rejected', (float('nan'), 0., 0.), ChassisCmd.VELOCITY),
                                        ('unknown_mode_rejected', (1., 0., 0.), 255)]:
                send(vector, kind, .16)
                assert equal(received[-1][1], (0., 0., 0.)), label
                report['checks'][label] = True
            final_vector = (.5, -.4, .3)
            last_sent = send(final_vector)
            assert equal(received[-1][1], final_vector), 'final vector missing'
            spin(.45)
            zero_times = [stamp for stamp, value in received
                          if stamp > last_sent and equal(value, (0., 0., 0.))]
            assert zero_times, 'input timeout did not produce zero'
            delay = min(zero_times) - last_sent
            assert .20 <= delay <= .38, ('timeout delay', delay)
            report['checks']['timeout_zero_after_wall_seconds'] = round(delay, 4)
            subscriber.wait(timeout=12.)
            adapter.send_signal(signal.SIGINT)
            adapter.wait(timeout=3.)
        lines = output.with_suffix('.subscriber.log').read_text().splitlines()
        original = json.loads(next(line for line in lines if line.startswith('{')))
        assert subscriber.returncode == 0, 'original subscriber failed'
        assert original['observed_frames'] > 20 and original['successful_original_reads'] > 0
        for vector in vectors + [final_vector, (0., 0., 0.)]:
            assert any(equal((v['vx'], v['vy'], v['wz']), vector)
                       for v in original['original_values_seen']), (
                'supplied subscriber did not observe', vector)
        report.update(passed=True, original_subscriber=original, output_frames=len(received))
    except Exception as error:
        report['error'] = str(error)
    finally:
        for process in processes:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=3.)
        node.destroy_node()
        rclpy.shutdown()
        output.with_suffix('.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
