#!/usr/bin/env python3
"""Verify blank-map exploration, pause/manual handoff, resume and map saving.

Start run_mapping.sh first.  Only the acceptance observer reads the SDF;
autonomous_mapper consumes the online occupancy grid and odometry exclusively.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import urllib.request
import uuid

import numpy as np
import rclpy
from std_msgs.msg import String

from test_sim_arena import ArenaTest, WORLD, obstacles, summarise


def http(path, payload):
    request = urllib.request.Request('http://127.0.0.1:8088'+path,
        data=json.dumps(payload).encode(), headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(request, timeout=8) as response:
        result = json.load(response)
    if not result.get('ok'):
        raise RuntimeError(result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=240.)
    parser.add_argument('--distance',type=float,default=20.)
    parser.add_argument('--goals',type=int,default=3)
    parser.add_argument('--growth',type=float,default=30.)
    parser.add_argument('--output',default='validation/mapping')
    args = parser.parse_args()
    rclpy.init()
    node = ArenaTest(obstacles(WORLD))
    exploration = {}
    node.create_subscription(String,'/neupan_exploration_status',
                             lambda m: exploration.update(json.loads(m.data)),10)
    report = {'passed':False,'phases':{}}
    wall_deadline = time.monotonic()+args.seconds*4+90
    start = 0.

    def spin():
        rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()>wall_deadline:
            raise RuntimeError('mapping wall-clock deadline')
        if node.rows and min(node.rows[-1][6:8])<.005:
            raise RuntimeError('mapping footprint touches an obstacle')
        if node.rows and max(abs(v) for v in node.rows[-1][14:16])>.35:
            raise RuntimeError('mapping chassis tipped')

    def wait_until(predicate, seconds, reason):
        began = node.sim
        while not predicate():
            spin()
            if node.sim-began>seconds:
                raise RuntimeError(reason)

    def travelled():
        a = np.asarray(node.rows)
        return 0. if len(a)<2 else float(np.linalg.norm(np.diff(a[:,2:4],axis=0),axis=1).sum())

    try:
        ready_until = time.monotonic()+30
        while node.pose is None or not node.status or not exploration:
            spin()
            if time.monotonic()>ready_until:
                raise RuntimeError('mapping environment unavailable')
        node.leg = 0
        if node.status.get('global_map'):
            raise RuntimeError('mapping acceptance must start without a prior PGM')
        report['prior_map_loaded'] = False
        start = node.sim
        initial_area = float(exploration.get('known_area',0.))
        http('/api/exploration',{'action':'start'})
        last_report = node.sim
        while node.sim-start<args.seconds:
            spin()
            if exploration.get('mode')=='failed':
                raise RuntimeError(exploration.get('reason','exploration failed'))
            if node.sim-last_report>10:
                print(json.dumps({'sim':round(node.sim-start,1),'distance':round(travelled(),1),
                    'exploration':exploration}),flush=True)
                last_report=node.sim
            if (travelled()>=args.distance and exploration.get('goals_sent',0)>=args.goals
                    and exploration.get('known_area',0.)-initial_area>=args.growth):
                break
            if exploration.get('mode')=='complete':
                raise RuntimeError('exploration completed before meaningful map growth/motion')
        else:
            raise RuntimeError('insufficient autonomous exploration progress')
        report['phases']['exploration'] = dict(exploration,metres=round(travelled(),2),
                                               known_area_growth=round(exploration['known_area']-initial_area,2))

        http('/api/exploration',{'action':'pause'})
        wait_until(lambda: exploration.get('mode')=='paused' and node.speed<.08,10.,'pause did not stop')
        report['phases']['pause']={'passed':True,'speed':round(node.speed,3)}

        # Revisit a point just travelled through, providing a real manual goal.
        previous = next((r for r in reversed(node.rows)
                         if .9<math.hypot(r[2]-node.pose[0],r[3]-node.pose[1])<1.4),None)
        if previous is None:
            raise RuntimeError('no safe traversed manual handoff point')
        goal = [float(previous[2]),float(previous[3])]
        http('/api/goal',{'x':goal[0],'y':goal[1]})
        wait_until(lambda: node.status.get('mode')=='arrived' and node.speed<.08
                   and math.hypot(node.pose[0]-goal[0],node.pose[1]-goal[1])<.4,
                   25.,'manual goal handoff did not arrive')
        report['phases']['manual']={'passed':exploration.get('mode')=='paused','goal':goal}
        if not report['phases']['manual']['passed']:
            raise RuntimeError('autonomous selector remained active after manual handoff')

        before = travelled()
        http('/api/exploration',{'action':'start'})
        wait_until(lambda: exploration.get('mode')=='exploring' and travelled()-before>3.,
                   55.,'exploration resume made no progress')
        report['phases']['resume']={'passed':True,'metres':round(travelled()-before,2)}
        http('/api/exploration',{'action':'stop'})
        wait_until(lambda: exploration.get('mode')=='idle' and node.speed<.08,10.,'stop did not stop')
        saved = http('/api/map/save',{'name':'mapping_validation_'+uuid.uuid4().hex[:8]})
        prefix=Path(saved['prefix'])
        if not prefix.with_suffix('.yaml').is_file() or not prefix.with_suffix('.pgm').is_file():
            raise RuntimeError('map save acknowledged before files exist')
        report['phases']['save']={'passed':True,'yaml':str(prefix.with_suffix('.yaml'))}
        report['metrics']=summarise(node.rows,node.pose[:2],start)
        report['exploration']=dict(exploration)
        report['passed']=True
        print(json.dumps(report),flush=True)
    except Exception as exc:
        report['error']=str(exc)
        print('FAIL: '+str(exc),flush=True)
    finally:
        try:
            http('/api/exploration',{'action':'stop'})
        except Exception:
            pass
        out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True)
        with open(str(out)+'.csv','w') as stream:
            writer=csv.writer(stream)
            writer.writerow(['leg','sim','x','y','yaw','speed','static_clearance','peer_clearance',
                             'cmd_x','cmd_y','raw_x','raw_y','dune_distance','solve_ms','roll','pitch','map_guard_count'])
            writer.writerows(node.rows)
        Path(str(out)+'.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
