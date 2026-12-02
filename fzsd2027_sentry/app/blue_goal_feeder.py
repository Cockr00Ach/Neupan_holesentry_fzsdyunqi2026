#!/usr/bin/env python3
"""Feed patrol goals to a blue sentry's NeuPAN bridge.

The blue cars use the same proven NeuPAN bridge as the red car (stable path
following and avoidance).  This node only publishes the next goal pose every
`period` seconds (or after arriving), so the bridge does the driving.
"""
import math
import json

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


class GoalFeeder(Node):
    def __init__(self):
        super().__init__('blue_goal_feeder')
        self.declare_parameter('robot_ns', 'blue_standard_robot1')
        self.declare_parameter('odom_topic', '')
        self.declare_parameter('goals', [10.0, 4.0, 5.0, 6.0, -5.0, 7.0,
                                         -14.0, 7.0, -15.0, 2.0, 0.0, 2.0])
        self.declare_parameter('period', 60.0)
        self.declare_parameter('arrive_distance', 1.2)

        self.robot_ns = str(self.get_parameter('robot_ns').value).strip('/')
        self.odom_topic = str(self.get_parameter('odom_topic').value) or \
            f'/{self.robot_ns}/chassis_odometry_gt'
        raw = [float(v) for v in (self.get_parameter('goals').value or [])]
        self.goals = [(raw[i], raw[i + 1]) for i in range(0, len(raw) - 1, 2)]
        self.period = float(self.get_parameter('period').value)
        self.arrive_distance = float(self.get_parameter('arrive_distance').value)

        self.pose = None
        self.index = -1
        self.last_goal_time = 0.0
        self.last_send_time = 0.0
        self.acknowledged_goal = None

        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.goal_pub = self.create_publisher(
            PoseStamped, f'/{self.robot_ns}/goal_pose', 10)
        self.create_subscription(String, f'/{self.robot_ns}/neupan_status', self.status_cb, 10)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'goal feeder ready: {self.robot_ns}, {len(self.goals)} goals, '
            f'period {self.period:.1f}s')

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def status_cb(self, msg):
        try:
            self.acknowledged_goal = json.loads(msg.data).get('goal')
        except (ValueError, TypeError, AttributeError):
            pass

    def tick(self):
        if self.pose is None or not self.goals:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.index < 0:
            self.next_goal()
            return
        gx, gy = self.goals[self.index]
        ack = self.acknowledged_goal
        if not ack or math.hypot(ack[0] - gx, ack[1] - gy) > .02:
            if now - self.last_send_time > 1.0:
                self.publish_current_goal()
            return
        d = math.hypot(gx - self.pose[0], gy - self.pose[1])
        if d < self.arrive_distance or (now - self.last_goal_time) > self.period:
            self.next_goal()

    def next_goal(self):
        self.index = (self.index + 1) % len(self.goals)
        self.last_goal_time = self.get_clock().now().nanoseconds * 1e-9
        self.publish_current_goal()
        gx, gy = self.goals[self.index]
        self.get_logger().info(f'goal {self.index + 1}/{len(self.goals)}: '
                               f'({gx:.2f}, {gy:.2f})')

    def publish_current_goal(self):
        gx, gy = self.goals[self.index]
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(gx)
        msg.pose.position.y = float(gy)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.last_send_time = self.get_clock().now().nanoseconds * 1e-9


def main():
    rclpy.init()
    node = GoalFeeder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
