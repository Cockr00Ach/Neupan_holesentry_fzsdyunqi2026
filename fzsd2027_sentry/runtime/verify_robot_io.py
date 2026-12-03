#!/usr/bin/env python3
"""Dry-run ROS contract verification with synthetic inputs; never a hardware test."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import Odometry,OccupancyGrid
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy,DurabilityPolicy
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String,Empty

ROOT=Path(__file__).resolve().parents[1]


def main():
    if os.environ.get('ROS_DOMAIN_ID')!='43':
        raise RuntimeError('Run this synthetic-input test with ROS_DOMAIN_ID=43')
    report={'passed':False,'synthetic_inputs':True,'physical_hardware_tested':False,'serial_started':False}
    rclpy.init();node=rclpy.create_node('fzsd2027_dry_input_verification')
    odom=node.create_publisher(Odometry,'/robot/odometry',10)
    cloud=node.create_publisher(PointCloud2,'/robot/lidar/points',qos_profile_sensor_data)
    goal=node.create_publisher(PoseStamped,'/goal_pose',10)
    cancel=node.create_publisher(Empty,'/fzsd2027_sentry/cancel',10)
    values=[];status={};known={'cells':0}
    node.create_subscription(Twist,'/fzsd2027_sentry/preview/cmd_vel',
        lambda m:values.append([m.linear.x,m.linear.y,m.angular.z]),10)
    node.create_subscription(String,'/neupan_status',lambda m:status.update(json.loads(m.data)),10)
    node.create_subscription(OccupancyGrid,'/neupan_map',
        lambda m:known.update(cells=sum(v>=0 for v in m.data)),
        QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    angle=np.linspace(0.,2*math.pi,160,endpoint=False)
    floor=np.vstack([np.column_stack([radius*np.cos(angle),radius*np.sin(angle),np.full(len(angle),-.506)])
                     for radius in (1.1,1.3,1.6,2.,2.5,3.5,4.5)])
    obstacle=np.array([[3.,y,z-.506] for y in np.linspace(-1.,1.,30) for z in (.2,.4,.6)])
    points=np.vstack([floor,obstacle]).astype('<f4')
    last_cloud=0.

    def spin(seconds):
        nonlocal last_cloud
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            now=node.get_clock().now().to_msg()
            message=Odometry();message.header.stamp=now;message.header.frame_id='map'
            message.child_frame_id='base_footprint';message.pose.pose.position.z=.076
            message.pose.pose.orientation.w=1.;odom.publish(message)
            if time.monotonic()-last_cloud>.10:
                message=PointCloud2();message.header.stamp=now;message.header.frame_id='neupan_sensor'
                message.height=1;message.width=len(points);message.point_step=12;message.row_step=len(points)*12
                message.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
                                for i,k in enumerate(('x','y','z'))]
                message.is_dense=True;message.data=points.tobytes();cloud.publish(message)
                last_cloud=time.monotonic()
            rclpy.spin_once(node,timeout_sec=.02)

    log=(ROOT/'verification/robot_dry_run.log').open('w')
    child=subprocess.Popen(['bash',str(ROOT/'run_robot.sh'),'--dry-run','--mapping','--port','8091',
                           '--mapping-output',str(ROOT/'verification/mock_mapping/robot_mapping_latest')],
                           stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline=time.monotonic()+35.
        while not status or known['cells']<30:
            spin(.1)
            if child.poll() is not None:raise RuntimeError('robot entry exited; see robot_dry_run.log')
            if time.monotonic()>deadline:raise RuntimeError('mock-input ROS pipeline unavailable')
        state=json.loads((ROOT/'run/robot.json').read_text())
        if not state['dry_run']:raise RuntimeError('test requires isolated output')
        message=PoseStamped();message.header.frame_id='map';message.pose.position.x=1.
        message.pose.orientation.w=1.;goal.publish(message)
        sent=time.monotonic()
        while not any(math.hypot(v[0],v[1])>.02 for v in values):
            spin(.1)
            if time.monotonic()-sent>8.:raise RuntimeError('planner did not produce isolated preview velocity')
        spin(.3)
        with urllib.request.urlopen('http://127.0.0.1:8091/api/health',timeout=3) as response:
            health=json.load(response)
        if not health['ros']:raise RuntimeError('real-profile web remapping failed')
        cancel.publish(Empty());spin(.6)
        maximum=max(math.hypot(v[0],v[1]) for v in values)
        if maximum>.6061:raise RuntimeError('commissioning velocity cap was exceeded')
        if not values or max(map(abs,values[-1]))>1e-6:raise RuntimeError('cancel did not produce zero')
        report.update(passed=True,preview_frames=len(values),max_preview_linear=maximum,
                      last_preview=values[-1],known_map_cells=known['cells'],web_health=health,
                      robot_entry=state)
    except Exception as error:
        report['error']=str(error)
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:child.wait(timeout=10.)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        log.close();node.destroy_node();rclpy.shutdown()
        (ROOT/'verification/robot_io.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
