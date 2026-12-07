#!/usr/bin/env python3
"""Publish gated chassis velocity as geometry_msgs/msg/Twist for external subscribers."""
import argparse
import json
import math
import struct
import signal
import time
from dataclasses import dataclass, field


@dataclass
class SensorFreshnessGate:
    """Require measured, advancing Odometry and XYZ clouds before motion.

    Receipt age uses monotonic time, while source age uses the ROS clock.
    ``generation`` changes when a previously healthy stream is interrupted,
    so recovering sensors cannot replay a command cached before the outage.
    This class does not import ROS and can be exercised with message objects.
    """

    timeout: float = .35
    received: dict = field(default_factory=lambda: dict(odometry=None, points=None))
    stamps: dict = field(default_factory=lambda: dict(odometry=None, points=None))
    generation: int = 0
    reason: str = 'missing_odometry'
    healthy: bool = False
    last_wall: float | None = None
    last_ros: float | None = None

    def __post_init__(self):
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('sensor timeout must be finite and positive')

    def _unready(self, reason):
        if self.healthy:
            self.generation += 1
        self.healthy = False
        self.reason = reason
        return False

    def _clock(self, now, ros_now):
        try:
            valid = (math.isfinite(now) and now >= 0. and
                     math.isfinite(ros_now) and ros_now > 0.)
        except TypeError:
            valid = False
        if not valid:
            self.received = dict(odometry=None, points=None)
            return self._unready('invalid_clock')
        reset = ((self.last_wall is not None and now < self.last_wall) or
                 (self.last_ros is not None and ros_now < self.last_ros))
        self.last_wall, self.last_ros = now, ros_now
        if reset:
            self.received = dict(odometry=None, points=None)
            self.stamps = dict(odometry=None, points=None)
            return self._unready('clock_reset')
        return True

    def _refresh(self, now, ros_now):
        for kind in ('odometry', 'points'):
            received, stamp = self.received[kind], self.stamps[kind]
            if received is None or stamp is None:
                return self._unready('missing_' + kind)
            if not 0. <= now - received < self.timeout:
                return self._unready('stale_' + kind)
            if not 0. <= ros_now - stamp < self.timeout:
                return self._unready('stale_source_' + kind)
        self.healthy, self.reason = True, 'ready'
        return True

    def ready(self, now, ros_now):
        return self._clock(now, ros_now) and self._refresh(now, ros_now)

    @staticmethod
    def _source_stamp(message):
        stamp = message.header.stamp
        sec, nanosec = float(stamp.sec), float(stamp.nanosec)
        if not (math.isfinite(sec) and math.isfinite(nanosec) and
                sec >= 0. and 0. <= nanosec < 1.e9 and message.header.frame_id):
            raise ValueError('invalid header')
        return sec + nanosec * 1.e-9

    @staticmethod
    def _valid_odometry(message):
        pose, twist = message.pose.pose, message.twist.twist
        position, orientation = pose.position, pose.orientation
        values = (position.x, position.y, position.z, orientation.x,
                  orientation.y, orientation.z, orientation.w,
                  twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z)
        norm = sum(value * value for value in values[3:7])
        return (bool(message.child_frame_id) and all(math.isfinite(v) for v in values)
                and abs(norm - 1.) <= 1.e-3)

    @staticmethod
    def _valid_points(message):
        width, height = int(message.width), int(message.height)
        step, row_step = int(message.point_step), int(message.row_step)
        if width <= 0 or height <= 0 or step <= 0 or row_step < width * step:
            return False
        data = memoryview(message.data)
        if len(data) < row_step * height:
            return False
        fields = {f.name: f for f in message.fields}
        readers = []
        for name in ('x', 'y', 'z'):
            f = fields[name]
            kind = {7: 'f', 8: 'd'}.get(f.datatype)
            if kind is None or f.count != 1:
                return False
            reader = struct.Struct(('>' if message.is_bigendian else '<') + kind)
            if f.offset < 0 or f.offset + reader.size > step:
                return False
            readers.append((f.offset, reader))
        # NaN holes are normal in some organized clouds, but a completely
        # empty/nonfinite scan must never refresh the sensor watchdog.
        return any(all(math.isfinite(reader.unpack_from(data, row * row_step + col * step + offset)[0])
                       for offset, reader in readers)
                   for row in range(height) for col in range(width))

    def _observe(self, kind, message, now, ros_now, validate):
        if not self._clock(now, ros_now):
            return False
        # Notice an outage before overwriting the old receipt time. This also
        # covers recovery between two command timer callbacks.
        self._refresh(now, ros_now)
        try:
            stamp = self._source_stamp(message)
            previous = self.stamps[kind]
            valid = (stamp > 0. and 0. <= ros_now - stamp < self.timeout and
                     (previous is None or stamp > previous) and validate(message))
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError, struct.error):
            valid = False
        if not valid:
            self.received[kind] = None
            return self._unready('invalid_' + kind)
        self.received[kind], self.stamps[kind] = now, stamp
        self._refresh(now, ros_now)
        return True

    def observe_odometry(self, message, now, ros_now):
        return self._observe('odometry', message, now, ros_now, self._valid_odometry)

    def observe_points(self, message, now, ros_now):
        return self._observe('points', message, now, ros_now, self._valid_points)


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
    sensors: SensorFreshnessGate | None = None
    sensor_generation: int | None = None

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in (
                self.timeout, self.max_linear, self.max_angular)):
            raise ValueError('timeout and limits must be finite and positive')

    def clear(self, reason):
        self.last_time = None
        self.velocity = (0., 0., 0.)
        self.reason = reason
        self.sensor_generation = None
        return self.velocity

    def observe(self, command, now, velocity_type, ros_now=None):
        if self.sensors is not None and not self.sensors.ready(now, ros_now):
            self.rejected += 1
            return self.clear('sensor_' + self.sensors.reason)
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
            self.clear(reason)
            self.rejected += 1
        else:
            self.last_time = now
            self.velocity = (float(values[0]), float(values[1]), float(values[5]))
            self.reason = 'velocity'
            self.accepted += 1
            if self.sensors is not None:
                self.sensor_generation = self.sensors.generation
        return self.velocity

    def output(self, now, ros_now=None):
        if self.sensors is not None:
            if not self.sensors.ready(now, ros_now):
                return self.clear('sensor_' + self.sensors.reason)
            if self.last_time is not None and self.sensor_generation != self.sensors.generation:
                return self.clear('sensor_recovery_requires_command')
        if self.last_time is not None and not 0 <= now - self.last_time < self.timeout:
            self.clear('timeout')
        return self.velocity


def main(argv=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from rclpy.signals import SignalHandlerOptions
    from rmoss_interfaces.msg import ChassisCmd

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-topic', default='/red_standard_robot1/robot_base/chassis_cmd')
    parser.add_argument('--output-topic', default='/red_standard_robot1/cmd_vel')
    parser.add_argument('--publish-rate', type=float, default=50., help='fixed Twist publication rate in Hz')
    parser.add_argument('--linear-sign', type=int, choices=(-1, 1), default=1,
                        help='receiver planar axis convention; -1 matches fzsd2025 hardware output')
    parser.add_argument('--timeout', type=float, default=.25)
    parser.add_argument('--max-linear', type=float, default=5.)
    parser.add_argument('--max-angular', type=float, default=5.)
    parser.add_argument('--odom-topic', help='enable measured Odometry freshness gating with --points-topic')
    parser.add_argument('--points-topic', help='enable measured XYZ PointCloud2 freshness gating with --odom-topic')
    parser.add_argument('--sensor-timeout', type=float, default=.35)
    parser.add_argument('--seconds', type=float, default=0., help='0 keeps running; otherwise wall-clock bound')
    args, ros_args = parser.parse_known_args(argv)
    if args.input_topic == args.output_topic:
        parser.error('input and output topics must differ')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('seconds must be finite and nonnegative')
    if bool(args.odom_topic) != bool(args.points_topic):
        parser.error('--odom-topic and --points-topic must be supplied together')
    if not math.isfinite(args.sensor_timeout) or args.sensor_timeout <= 0:
        parser.error('sensor-timeout must be finite and positive')
    if not math.isfinite(args.publish_rate) or not 1. <= args.publish_rate <= 200.:
        parser.error('publish-rate must be finite and between 1 and 200 Hz')
    sensors = SensorFreshnessGate(args.sensor_timeout) if args.odom_topic else None
    gate = VelocityGate(args.timeout, args.max_linear, args.max_angular, sensors=sensors)
    # Own signals so zero velocity can be sent while the ROS context is alive.
    requested_stop = False
    def request_stop(*_):
        nonlocal requested_stop
        requested_stop = True
    previous_signals = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    for sig in previous_signals: signal.signal(sig, request_stop)

    class TwistOutput(Node):
        def __init__(self):
            super().__init__('neupan_twist_output')
            self.publisher = self.create_publisher(Twist, args.output_topic,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST))
            self.subscription = self.create_subscription(ChassisCmd, args.input_topic, self.receive, 10)
            if sensors is not None:
                self.odom_subscription = self.create_subscription(Odometry, args.odom_topic,
                    lambda message: sensors.observe_odometry(message, time.monotonic(), self.ros_time()), 10)
                self.points_subscription = self.create_subscription(PointCloud2, args.points_topic,
                    lambda message: sensors.observe_points(message, time.monotonic(), self.ros_time()),
                    qos_profile_sensor_data)
            # A steady wall clock expires commands even when simulated time pauses.
            self.timer = self.create_timer(1./args.publish_rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def publish(self, velocity):
            message = Twist()
            message.linear.x = args.linear_sign * velocity[0]
            message.linear.y = args.linear_sign * velocity[1]
            message.angular.z = velocity[2]
            self.publisher.publish(message)

        def ros_time(self):
            return self.get_clock().now().nanoseconds * 1.e-9

        def receive(self, command):
            prior_rejections = gate.rejected
            gate.observe(command, time.monotonic(), ChassisCmd.VELOCITY, self.ros_time())
            if gate.rejected > prior_rejections:
                self.get_logger().warning('Rejected command; published zero: ' + gate.reason,
                                          throttle_duration_sec=2.)

        def tick(self):
            self.publish((0., 0., 0.) if requested_stop else
                         gate.output(time.monotonic(), self.ros_time()))

    node = TwistOutput()
    started = time.monotonic()
    try:
        while rclpy.ok() and not requested_stop and (args.seconds == 0 or time.monotonic() - started < args.seconds):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        requested_stop = True
        gate.clear('shutdown')
        if rclpy.ok():
            # Repeat a brief zero burst; a single best-effort receiver frame
            # could be lost while the endpoint is being destroyed.
            zero_until = time.monotonic()+.12
            while rclpy.ok() and time.monotonic()<zero_until:
                node.publish((0., 0., 0.))
                rclpy.spin_once(node, timeout_sec=.02)
        print(json.dumps({'serial_opened': False, 'input_topic': args.input_topic,
                          'output_topic': args.output_topic, 'message_type': 'geometry_msgs/msg/Twist',
                          'publish_rate_hz': args.publish_rate, 'qos': 'reliable/volatile/keep_last:1',
                          'linear_sign': args.linear_sign,
                          'accepted': gate.accepted,
                          'rejected': gate.rejected, 'last_reason': gate.reason,
                          'sensor_topics': {'odometry': args.odom_topic, 'points': args.points_topic},
                          'sensor_reason': sensors.reason if sensors is not None else 'disabled',
                          'seconds': time.monotonic() - started}), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous_signals.items(): signal.signal(sig, handler)


if __name__ == '__main__':
    main()
