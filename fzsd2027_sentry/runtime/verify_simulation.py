#!/usr/bin/env python3
"""Bounded migration smoke: real Gazebo movement and independently checked clearance."""
import json
from pathlib import Path
import sys
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'app')]
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data,DurabilityPolicy,QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Empty
from test_sim_arena import ArenaTest,WORLD,obstacles,summarise


def main():
    rclpy.init()
    node=ArenaTest(obstacles(WORLD))
    seen={'raw_clouds':0,'global_map_cells':0}
    def cloud(_):seen['raw_clouds']+=1
    def grid(m):seen['global_map_cells']=len(m.data)
    node.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',cloud,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/neupan_global_map',grid,QoSProfile(depth=1,
        reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    result={'passed':False,'kind':'actual Gazebo, not real hardware','root':str(ROOT)}
    end=time.monotonic()+90.
    try:
        while node.pose is None or not node.status or seen['raw_clouds']<3:
            rclpy.spin_once(node,timeout_sec=.03)
            if time.monotonic()>end:raise RuntimeError('simulation inputs unavailable')
        start_pose=list(node.pose);began=node.sim;goal=(-11.,0.);node.leg=0
        node.goal(goal);last_sent=node.sim;settled=None
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.03)
            if node.rows and min(node.rows[-1][6:8])<.25:
                raise RuntimeError('independent clearance below .25m')
            if node.status.get('mode')=='failed':raise RuntimeError('planner failed')
            if node.sim-last_sent>1. and node.status.get('goal') is None:
                node.goal(goal);last_sent=node.sim
            arrived=(np.linalg.norm(np.asarray(node.pose[:2])-goal)<.4
                     and node.speed<.08 and node.status.get('mode')=='arrived')
            settled=node.sim if arrived and settled is None else settled if arrived else None
            if settled is not None and node.sim-settled>.6:break
        else:raise RuntimeError('goal did not arrive within wall deadline')
        result.update(metrics=summarise(node.rows,goal,began),start_pose=start_pose,
                      end_pose=list(node.pose),inputs=seen,global_map=node.status.get('global_map'))
        if np.linalg.norm(np.asarray(node.pose[:2])-start_pose[:2])<2.:
            raise RuntimeError('no substantial actual movement')
        if not Path(result['global_map']).resolve().is_relative_to(ROOT):
            raise RuntimeError('planner loaded a map outside this folder')
        with urllib.request.urlopen('http://127.0.0.1:8088/api/health',timeout=3) as response:
            result['web_health']=json.load(response)
        if not result['web_health']['ros']:raise RuntimeError('web ROS bridge unavailable')
        if seen['global_map_cells']!=480000:raise RuntimeError('PGM publication missing')
        result['passed']=True
    except Exception as error:
        result['error']=str(error)
    finally:
        node.cancel.publish(Empty());node.destroy_node();rclpy.shutdown()
        (ROOT/'verification/simulation.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
