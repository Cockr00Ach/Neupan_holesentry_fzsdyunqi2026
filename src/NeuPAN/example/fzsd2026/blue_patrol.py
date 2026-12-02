#!/usr/bin/env python3
"""Kinematic patrol for the blue cars (deterministic dynamic-obstacle test).

The two blue robot models are teleported along clear lanes with Gazebo's
/world/default/set_pose service.  They stay upright regardless of physics, keep
publishing lidar/odometry, and cross the red car's corridor so NeuPAN has real
moving obstacles to avoid.  (The bridge/auto-explorer controllers are kept as
the exploration experiments; this node is the reliable demo driver.)
"""
import math
import os
import subprocess

import rclpy
from rclpy.node import Node

DEVNULL = subprocess.DEVNULL


class Patrol(Node):
    def __init__(self):
        super().__init__('blue_patrol')
        self.rate = 8.0
        # (model, x, y_min, y_max, speed_mps)
        self.lanes = [
            ('blue_standard_robot1', -18.3, -8.0, 8.0, 0.7),
            ('blue_standard_robot2', 8.5, -10.0, 10.0, 0.7),
        ]
        self.state = {name: [y0, 1] for name, _x, y0, _y1, _s in self.lanes}
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info('kinematic blue patrol running')

    def tick(self):
        dt = 1.0 / self.rate
        for name, x, y0, y1, speed in self.lanes:
            st = self.state[name]
            y, direction = st
            y += direction * speed * dt
            if y >= y1:
                y, direction = y1, -1
            elif y <= y0:
                y, direction = y0, 1
            st[0], st[1] = y, direction
            yaw = math.pi / 2.0 if direction > 0 else -math.pi / 2.0
            self.set_pose(name, x, y, yaw)

    def set_pose(self, name, x, y, yaw):
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        req = (f'name: "{name}" '
               f'position: {{ x: {x:.3f} y: {y:.3f} z: 0.10 }} '
               f'orientation: {{ x: 0 y: 0 z: {qz:.5f} w: {qw:.5f} }}')
        subprocess.Popen(
            ['ign', 'service', '-s', '/world/default/set_pose',
             '--reqtype', 'ignition.msgs.Pose',
             '--reptype', 'ignition.msgs.Boolean',
             '--timeout', '300', '--req', req],
            stdout=DEVNULL, stderr=DEVNULL)


def main():
    rclpy.init()
    node = Patrol()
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
