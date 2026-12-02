#!/usr/bin/env python3
"""Observe blank-map exploration through completion, independently of its planner.

Only this acceptance observer reads the reference PGM/SDF. The robot receives
online observations exclusively. Checks coverage of the connected, traversable
ground truth, actual chassis clearance, completion, and saved-map semantics.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import uuid

import numpy as np
from PIL import Image
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from scipy import ndimage
from std_msgs.msg import String
import yaml

from global_planner import GlobalPlanner
from test_sim_arena import ArenaTest, WORLD, obstacles, summarise
from test_sim_mapping import http


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=600.)
    parser.add_argument('--coverage', type=float, default=.95)
    parser.add_argument('--min-clearance', type=float, default=.25)
    parser.add_argument('--max-false-free-area', type=float, default=0.,
                        help='maximum confirmed free area inside eroded solid obstacles [m2]')
    parser.add_argument('--output', default='validation/exploration_complete')
    args = parser.parse_args()
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    truth_path = Path(__file__).parent/'map/big_arena.yaml'
    cfg = yaml.safe_load(truth_path.read_text())
    pixels = np.asarray(Image.open(truth_path.parent/cfg['image']))
    occupied = (pixels/255. if cfg.get('negate') else 1.-pixels/255.) >= cfg['occupied_thresh']
    occupied = occupied[::-1]
    resolution = float(cfg['resolution'])
    clearance = ndimage.distance_transform_edt(~occupied)*resolution
    regions, _ = ndimage.label(clearance >= .55, structure=np.ones((3,3)))
    solid_interior = ndimage.distance_transform_edt(occupied)*resolution > .10
    rclpy.init()
    node = ArenaTest(obstacles(WORLD))
    exploration, online = {}, {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_map(msg):
        online['data'] = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height,msg.info.width)
        online['resolution'] = msg.info.resolution
        online['origin'] = [msg.info.origin.position.x,msg.info.origin.position.y]
        online['version'] = online.get('version',0)+1
        online['stamp'] = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    node.create_subscription(OccupancyGrid,'/neupan_map',on_map,qos)
    node.create_subscription(String,'/neupan_exploration_status',lambda m:exploration.update(json.loads(m.data)),10)
    report = {'passed':False, 'prior_map_loaded':False}
    history = []
    wall_end = time.monotonic()+args.seconds*4+90
    start = 0.

    def archive_logs():
        for source,suffix in [('neupan_bridge.log','bridge.log'),
                              ('autonomous_mapper.log','explorer.log'),
                              ('map_builder.log','mapper.log')]:
            path = Path('/tmp/neupan_run')/source
            if path.exists():
                Path(str(out)+'.'+suffix).write_bytes(path.read_bytes())

    def spin():
        rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()>wall_end:
            raise RuntimeError('exploration wall-clock deadline')
        if node.rows and min(node.rows[-1][6:8]) < args.min_clearance:
            raise RuntimeError('insufficient independent chassis clearance')
        if node.rows and max(abs(v) for v in node.rows[-1][14:16]) > .35:
            raise RuntimeError('chassis tipped')

    try:
        ready = time.monotonic()+30
        while node.pose is None or not node.status or not exploration or not online:
            spin()
            if time.monotonic()>ready:
                raise RuntimeError('online mapping stack unavailable')
        if node.status.get('global_map'):
            raise RuntimeError('exploration must not receive a prior PGM')
        if (online['data'].shape != occupied.shape
                or abs(online['resolution']-resolution)>1e-7
                or not np.allclose(online['origin'],cfg['origin'][:2])):
            raise RuntimeError('acceptance map geometry differs')
        x,y = np.floor((np.asarray(node.pose[:2])-cfg['origin'][:2])/resolution).astype(int)
        accessible = regions == regions[y,x]
        if not regions[y,x]:
            raise RuntimeError('ground-truth start is not traversable')
        node.leg = 0
        start = last_report = node.sim
        http('/api/exploration',{'action':'start'})
        settled = paused_since = None
        graded_version = -1
        while node.sim-start < args.seconds:
            spin()
            if online['version']!=graded_version:
                data = online['data']
                free = (data>=0)&(data<=25)
                coverage = float(np.count_nonzero((data>=0)&accessible)/accessible.sum())
                free_coverage = float(np.count_nonzero(free&accessible)/accessible.sum())
                false_free_area = float(np.count_nonzero(free&solid_interior)*resolution**2)
                graded_version = online['version']
                if false_free_area > args.max_false_free_area:
                    raise RuntimeError('online map contains confirmed free space inside solid obstacles')
            snapshot = {'sim':round(node.sim-start,2), 'mode':exploration.get('mode'),
                        'reason':exploration.get('reason'), 'goals':exploration.get('goals_sent',0),
                        'handoffs':exploration.get('handoffs',0),
                        'expected_gain':exploration.get('active_expected_gain'),
                        'known_area':exploration.get('known_area',0),
                        'accessible_coverage':round(coverage,5),
                        'accessible_free_coverage':round(free_coverage,5),
                        'false_free_solid_area':round(false_free_area,4)}
            if node.sim-last_report>=15:
                history.append(snapshot)
                print(json.dumps(snapshot),flush=True)
                last_report = node.sim
                archive_logs()
            if exploration.get('mode')=='paused':
                paused_since = node.sim if paused_since is None else paused_since
                if node.sim-paused_since>30.:
                    raise RuntimeError('exploration remained paused: '+str(exploration.get('reason')))
            else:
                paused_since = None
            if exploration.get('mode')=='failed':
                raise RuntimeError(exploration.get('reason','exploration failed'))
            if exploration.get('mode')=='complete' and node.speed<.08:
                settled = node.sim if settled is None else settled
                if node.sim-settled>.6:
                    history.append(snapshot)
                    if free_coverage<args.coverage:
                        raise RuntimeError('exploration declared complete below required accessible free coverage')
                    if false_free_area>args.max_false_free_area:
                        raise RuntimeError('saved geometry contains false free space inside solid obstacles')
                    break
            else:
                settled = None
        else:
            raise RuntimeError('exploration did not complete within simulation deadline')
        saved = http('/api/map/save',{'name':'exploration_complete_'+uuid.uuid4().hex[:8]})
        exploration_metrics = summarise(node.rows,node.pose[:2],start)
        report.update(exploration=dict(exploration),coverage=snapshot,
                      metrics=exploration_metrics,saved_map=saved['prefix'])
        gp = GlobalPlanner(str(Path(saved['prefix']).with_suffix('.yaml')),.75)
        gray = gp.pixel == 205
        if np.any(gray & ~gp.obstacle):
            raise RuntimeError('saved map interpreted unknown gray as free')
        if np.count_nonzero((gp.pixel[::-1]==254)&solid_interior)*resolution**2>args.max_false_free_area:
            raise RuntimeError('saved PGM contains confirmed free pixels inside solid obstacles')
        if not gp.is_free(node.pose[:2]):
            raise RuntimeError('saved map cannot plan from the actual stopping pose')
        candidates = node.rows[::max(1,len(node.rows)//200)][::-1]
        target = None
        for row in candidates:
            goal = [float(row[2]),float(row[3])]
            if 2.<math.dist(node.pose[:2],goal)<5. and gp.is_free(goal):
                route = gp.plan(node.pose[:2],goal)
                if route is not None:
                    target = goal
                    break
        if target is None:
            raise RuntimeError('saved map leaves the actual stopping pose disconnected from visited safe locations')
        http('/api/map/load',{'path':str(Path(saved['prefix']).with_suffix('.yaml'))})
        wait_started = node.sim
        while node.status.get('global_map')!=str(Path(saved['prefix']).with_suffix('.yaml')):
            spin()
            if node.sim-wait_started>5.:
                raise RuntimeError('saved map load not acknowledged')
        first_nav,nav_start = len(node.rows),node.sim
        node.leg = 1
        http('/api/goal',{'x':target[0],'y':target[1]})
        arrived_since = None
        while node.sim-nav_start<30.:
            spin()
            if (node.status.get('mode')=='arrived' and node.speed<.08
                    and math.dist(node.pose[:2],target)<.4):
                arrived_since = node.sim if arrived_since is None else arrived_since
                if node.sim-arrived_since>.6:
                    break
            else:
                arrived_since = None
        else:
            raise RuntimeError('saved-map navigation from actual stopping pose did not arrive')
        report.update(passed=True,saved_map_navigation=summarise(node.rows[first_nav:],target,nav_start))
    except Exception as exc:
        report['error'] = str(exc)
        report.setdefault('exploration',dict(exploration))
        report.setdefault('metrics',summarise(node.rows,node.pose[:2],start))
        print('FAIL: '+str(exc),flush=True)
    finally:
        archive_logs()
        if online:
            np.savez_compressed(str(out)+'.map.npz', **online)
        report['history'] = history
        Path(str(out)+'.json').write_text(json.dumps(report,indent=2)+'\n')
        with open(str(out)+'.csv','w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['leg','sim','x','y','yaw','speed','static_clearance','peer_clearance',
                             'cmd_x','cmd_y','raw_x','raw_y','dune_distance','solve_ms','roll','pitch','map_guard_count'])
            writer.writerows(node.rows)
        try:
            http('/api/exploration',{'action':'stop'})
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps({k:v for k,v in report.items() if k!='history'}),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
