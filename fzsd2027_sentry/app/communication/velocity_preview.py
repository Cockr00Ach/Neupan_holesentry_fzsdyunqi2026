#!/usr/bin/env python3
"""ROS-only, VELOCITY-only diagnostic adapter. No serial or hardware I/O."""
import argparse
import json
import math
import time
from dataclasses import dataclass


@dataclass
class VelocityGate:
    timeout: float = 0.25
    max_linear: float = 5.0
    max_angular: float = 5.0
    last_time: float | None = None
    velocity: tuple = (0.0, 0.0, 0.0)
    reason: str = 'no_input'
    accepted: int = 0
    rejected: int = 0

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in (
                self.timeout, self.max_linear, self.max_angular)):
            raise ValueError('timeout and limits must be finite and positive')

    def observe(self, command, now, velocity_type):
        values = (command.twist.linear.x, command.twist.linear.y,
                  command.twist.linear.z, command.twist.angular.x,
                  command.twist.angular.y, command.twist.angular.z)
        reason = None
        if command.type != velocity_type:
            reason = 'unsupported_type'
        elif not all(math.isfinite(v) for v in values):
            reason = 'nonfinite'
        elif any(abs(values[i]) > 1e-9 for i in (2, 3, 4)):
            reason = 'nonplanar'
        elif (math.hypot(values[0], values[1]) > self.max_linear or
              abs(values[5]) > self.max_angular):
            reason = 'over_limit'
        if reason:
            self.last_time = None
            self.velocity = (0., 0., 0.)
            self.reason = reason
            self.rejected += 1
        else:
            self.last_time = now
            self.velocity = (float(values[0]), float(values[1]), float(values[5]))
            self.reason = 'velocity'
            self.accepted += 1
        return self.velocity

    def output(self, now):
        if self.last_time is not None and not 0 <= now - self.last_time < self.timeout:
            self.last_time = None
            self.velocity = (0., 0., 0.)
            self.reason = 'timeout'
        return self.velocity


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from rmoss_interfaces.msg import ChassisCmd

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-topic', default='/red_standard_robot1/robot_base/chassis_cmd')
    parser.add_argument('--output-topic', default='/neupan_comm_preview/cmd_vel')
    parser.add_argument('--timeout', type=float, default=.25)
    parser.add_argument('--max-linear', type=float, default=5.)
    parser.add_argument('--max-angular', type=float, default=5.)
    parser.add_argument('--seconds', type=float, default=0., help='0 keeps running; otherwise wall-clock bound')
    args, ros_args = parser.parse_known_args()
    if args.input_topic == args.output_topic:
        parser.error('input and output topics must differ')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('seconds must be finite and nonnegative')
    gate = VelocityGate(args.timeout, args.max_linear, args.max_angular)
    rclpy.init(args=ros_args)

    class Preview(Node):
        def __init__(self):
            super().__init__('neupan_communication_preview')
            self.publisher = self.create_publisher(Twist, args.output_topic, 10)
            self.subscription = self.create_subscription(ChassisCmd, args.input_topic, self.receive, 10)
            # A steady wall clock expires commands even when simulated time pauses.
            self.timer = self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def publish(self, velocity):
            message = Twist()
            message.linear.x, message.linear.y, message.angular.z = velocity
            self.publisher.publish(message)

        def receive(self, command):
            prior_rejections = gate.rejected
            self.publish(gate.observe(command, time.monotonic(), ChassisCmd.VELOCITY))
            if gate.rejected > prior_rejections:
                self.get_logger().warning('Rejected command; published zero: ' + gate.reason)

        def tick(self):
            self.publish(gate.output(time.monotonic()))

    node = Preview()
    started = time.monotonic()
    try:
        while rclpy.ok() and (args.seconds == 0 or time.monotonic() - started < args.seconds):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish((0., 0., 0.))
        print(json.dumps({'serial_opened': False, 'input_topic': args.input_topic,
                          'output_topic': args.output_topic, 'accepted': gate.accepted,
                          'rejected': gate.rejected, 'last_reason': gate.reason,
                          'seconds': time.monotonic() - started}), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
