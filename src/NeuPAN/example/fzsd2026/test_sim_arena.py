#!/usr/bin/env python3
"""Full-arena acceptance with independent SDF geometry, simulation time and traces.

Start run_sim.sh --world big_arena --wait --gmap map/big_arena.yaml --nav-only,
then run this script.  Clearance uses the moving robot footprint against actual
SDF collisions, independently of NeuPAN's learned distance and sampled lidar.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String
from shapely import affinity
from shapely.geometry import Point, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
WORLD = HERE.parents[3] / 'src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/resource/worlds/big_arena_world.sdf'
ROUTES = {
    'short': [(15, 0), (15, 11), (-15, 11), (-15, -11), (15, -11), (15, 0)],
    'coverage': [(15, 0), (15, 11), (-15, 11), (-15, -11), (15, -11),
                 (15, 0), (-15, 0), (-15, 10), (15, -10), (-15, -10),
                 (15, 10), (-15, 0)],
    'crossing': [(15, 0), (-15, 0), (15, 0), (-15, 0)],
    'perimeter': [(18, 13), (-18, 13), (-18, -13), (18, -13), (18, 13), (-15, 0)],
    'walls': [(19, 14), (-19, 14), (-19, -14), (19, -14), (19, 14), (-15, 0)],
}


def obstacles(path):
    shapes = []
    for model in ET.parse(path).findall('.//world/model'):
        if model.get('name') == 'arena_ground':
            continue
        pose = [float(v) for v in model.findtext('pose', '0 0 0 0 0 0').split()]
        for geom in model.findall('.//collision/geometry'):
            if geom.find('box') is not None:
                sx, sy, _ = map(float, geom.findtext('box/size').split())
                shape = box(-sx / 2, -sy / 2, sx / 2, sy / 2)
            elif geom.find('cylinder') is not None:
                shape = Point(0, 0).buffer(float(geom.findtext('cylinder/radius')), resolution=32)
            else:
                continue
            shapes.append(affinity.translate(affinity.rotate(shape, pose[5], use_radians=True), pose[0], pose[1]))
    return unary_union(shapes)


class ArenaTest(Node):
    def __init__(self, geometry):
        super().__init__('neupan_arena_acceptance')
        self.geometry = geometry
        self.pose = None
        self.sim = 0.0
        self.speed = 0.0
        self.status = {}
        self.peers = {}
        self.peer_metrics = {}
        self.peer_pair_clearance = 100.
        self.peer_rows = []
        self.rows = []
        self.leg = -1
        self.last_sample = -1.0
        self.pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cancel = self.create_publisher(Empty, '/neupan_cancel', 10)
        self.create_subscription(Odometry, '/red_standard_robot1/chassis_odometry_gt', self.odom, 10)
        self.create_subscription(String, '/neupan_status', self.on_status, 10)
        for ns in ('blue_standard_robot1', 'blue_standard_robot2'):
            self.create_subscription(Odometry, f'/{ns}/chassis_odometry_gt', lambda m, n=ns: self.peer(m, n), 10)

    def peer(self, msg, ns):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.peers[ns] = (p.x, p.y, yaw)
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        metrics = self.peer_metrics.setdefault(ns, {'metres': 0., 'min_static_clearance': 100.,
                                                   'max_tilt_degrees': 0., 'last': None})
        last = metrics['last']
        if last is not None and stamp-last[0] < .10:
            return
        shape = affinity.translate(affinity.rotate(box(-.30,-.25,.30,.25), yaw, use_radians=True), p.x,p.y)
        clearance = shape.distance(self.geometry)
        metrics['min_static_clearance'] = min(metrics['min_static_clearance'], clearance)
        roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
        pitch = math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x))))
        metrics['max_tilt_degrees'] = max(metrics['max_tilt_degrees'], max(abs(roll),abs(pitch))*180/math.pi)
        if last is not None:
            metrics['metres'] += math.hypot(p.x-last[1], p.y-last[2])
        metrics['last'] = [stamp,p.x,p.y]
        self.peer_rows.append([ns,stamp,p.x,p.y,yaw,clearance,roll,pitch])
        for other, (x,y,angle) in self.peers.items():
            if other != ns:
                peer_shape = affinity.translate(affinity.rotate(box(-.30,-.25,.30,.25), angle, use_radians=True), x,y)
                self.peer_pair_clearance = min(self.peer_pair_clearance, shape.distance(peer_shape))

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
        pitch = math.asin(max(-1., min(1., 2 * (q.w*q.y - q.z*q.x))))
        self.pose = (p.x, p.y, yaw)
        self.sim = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)
        if self.leg < 0 or self.sim - self.last_sample < 0.045:
            return
        self.last_sample = self.sim
        footprint = affinity.translate(affinity.rotate(box(-.30, -.25, .30, .25), yaw, use_radians=True), p.x, p.y)
        clearance = footprint.distance(self.geometry)
        peer_clearance = min((footprint.distance(affinity.translate(
            affinity.rotate(box(-.30, -.25, .30, .25), angle, use_radians=True), x, y))
            for x, y, angle in self.peers.values()), default=100.)
        cmd = self.status.get('cmd', [0., 0.])
        raw = self.status.get('raw_action', [0., 0.])
        self.rows.append([self.leg, self.sim, p.x, p.y, yaw, self.speed,
                          clearance, peer_clearance, *cmd, *raw,
                          self.status.get('min_dist', 100), self.status.get('solve_ms', 0), roll, pitch,
                          self.status.get('map_guard_count', 0)])

    def goal(self, xy):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y = map(float, xy)
        msg.pose.orientation.w = 1.
        self.pub.publish(msg)


def summarise(rows, goal, start):
    a = np.asarray(rows)
    if not len(a):
        return {}
    distance = float(np.linalg.norm(np.diff(a[:, 2:4], axis=0), axis=1).sum())
    moving = a[a[:, 5] > .3]
    vel = a[:, 8:10]
    norm = np.linalg.norm(vel, axis=1)
    flips = int(np.sum((np.sum(vel[:-1] * vel[1:], axis=1) < 0) & (norm[:-1] > .3) & (norm[1:] > .3)))
    return {'goal': list(goal), 'sim_seconds': round(float(a[-1, 1]-start), 2),
            'metres': round(distance, 2), 'min_static_clearance': round(float(a[:, 6].min()), 3),
            'min_peer_clearance': round(float(a[:, 7].min()), 3),
            'cruise_speed': round(float(np.median(moving[:, 5])), 2) if len(moving) else 0.,
            'command_reversals': flips, 'solve_ms_p95': round(float(np.percentile(a[:, 13], 95)), 1),
            'max_tilt_degrees': round(float(np.max(np.abs(a[:, 14:16]))) * 180/math.pi, 2),
            'map_guard_interventions': int(a[-1, 16]-a[0, 16])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', choices=ROUTES, default='coverage')
    parser.add_argument('--goals', type=float, nargs='+', help='override route: x y x y ...')
    parser.add_argument('--timeout', type=float, default=100., help='per-goal simulation seconds')
    parser.add_argument('--output', default='/tmp/neupan_arena')
    parser.add_argument('--box', type=float, nargs=5, action='append', default=[],
                        metavar=('X','Y','LENGTH','WIDTH','YAW'),
                        help='independent geometry of an obstacle absent from PGM')
    parser.add_argument('--check-peers', action='store_true', help='also require blue cars to stay clear/upright')
    parser.add_argument('--min-clearance', type=float, default=.005,
                        help='minimum independent footprint clearance [m]')
    args = parser.parse_args()
    goals = ROUTES[args.route]
    if args.goals:
        if len(args.goals) % 2:
            parser.error('--goals needs x y pairs')
        goals = list(zip(args.goals[::2], args.goals[1::2]))
    rclpy.init()
    geometry = obstacles(WORLD)
    for x, y, sx, sy, yaw in args.box:
        shape = affinity.translate(affinity.rotate(box(-sx/2, -sy/2, sx/2, sy/2), yaw, use_radians=True), x, y)
        geometry = unary_union([geometry, shape])
    node = ArenaTest(geometry)
    result = []
    ok = False
    try:
        wait_until = time.monotonic()+20
        while node.pose is None or not node.status or node.pub.get_subscription_count() < 1:
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() > wait_until:
                raise RuntimeError('odometry/status unavailable')
        for leg, goal in enumerate(goals):
            node.leg = leg
            first = len(node.rows)
            start = node.sim
            node.goal(goal)
            arrived_since = None
            passed = False
            wall_start = time.monotonic()
            last_report = start
            last_send = start
            while node.sim-start < args.timeout and time.monotonic()-wall_start < args.timeout*4:
                rclpy.spin_once(node, timeout_sec=.02)
                if args.check_peers and (node.peer_pair_clearance < args.min_clearance or any(
                        p['min_static_clearance'] < args.min_clearance or p['max_tilt_degrees'] > 20.
                        for p in node.peer_metrics.values())):
                    print('FAIL: a blue car touches an obstacle or tips over', flush=True)
                    break
                acknowledged = node.status.get('goal')
                if (not acknowledged or math.hypot(acknowledged[0]-goal[0], acknowledged[1]-goal[1]) > .02) and node.sim-last_send > 1.:
                    node.goal(goal)
                    last_send = node.sim
                if len(node.rows) > first and min(node.rows[-1][6:8]) < args.min_clearance:
                    print('FAIL: insufficient static or peer footprint clearance', flush=True)
                    break
                if len(node.rows) > first and max(abs(v) for v in node.rows[-1][14:16]) > .35:
                    print('FAIL: chassis roll/pitch exceeds 20 degrees', flush=True)
                    break
                distance = math.hypot(node.pose[0]-goal[0], node.pose[1]-goal[1])
                if distance < .40 and node.speed < .08 and node.status.get('mode') == 'arrived':
                    arrived_since = node.sim if arrived_since is None else arrived_since
                    if node.sim-arrived_since > .6:
                        passed = True
                        break
                else:
                    arrived_since = None
                if node.sim-last_report >= 10.:
                    print(f'leg {leg+1}/{len(goals)} goal={goal} pose={np.round(node.pose[:2],2)} distance={distance:.2f} mode={node.status.get("mode")}', flush=True)
                    last_report = node.sim
            metrics = summarise(node.rows[first:], goal, start)
            metrics['passed'] = passed
            result.append(metrics)
            print(json.dumps(metrics), flush=True)
            if not passed:
                break
        ok = len(result) == len(goals) and all(r['passed'] for r in result)
        if args.check_peers and (len(node.peer_metrics) != 2 or any(
                peer['metres'] < 10. for peer in node.peer_metrics.values())):
            print('FAIL: both blue cars must physically travel at least 10 m', flush=True)
            ok = False
    finally:
        if rclpy.ok():
            node.cancel.publish(Empty())
        Path(args.output).parent.mkdir(parents=True, exist_ok=True)
        with open(args.output+'.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow(['leg','sim','x','y','yaw','speed','static_clearance','peer_clearance','cmd_x','cmd_y','raw_x','raw_y','dune_distance','solve_ms','roll','pitch','map_guard_count'])
            writer.writerows(node.rows)
        with open(args.output+'.peers.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow(['robot','sim','x','y','yaw','static_clearance','roll','pitch'])
            writer.writerows(node.peer_rows)
        peers = {ns: {k: round(v,3) for k,v in values.items() if k != 'last'}
                 for ns,values in node.peer_metrics.items()}
        Path(args.output+'.json').write_text(json.dumps({'passed':ok,'legs':result,
              'blue_robots': peers,'blue_pair_clearance': round(node.peer_pair_clearance,3)}, indent=2)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
