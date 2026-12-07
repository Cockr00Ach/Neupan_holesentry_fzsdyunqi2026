#!/usr/bin/env python3
"""Gazebo-only truth reference and velocity-frame adapter; never a real estimator."""
import argparse
import copy
import json
import math
import os
import time
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rmoss_interfaces.msg import ChassisCmd
from scipy.spatial.transform import Rotation
from processes import living


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot',default='red_standard_robot1')
    args=parser.parse_args()
    if (int(os.environ.get('ROS_DOMAIN_ID','0'))==0
            or not os.environ.get('IGN_PARTITION','').startswith('fzsd2027')
            or not any('gazebo' in p['command'] for p in living('sim'))):
        parser.error('requires an owned Gazebo simulation in a nonzero ROS domain')
    rclpy.init();node=rclpy.create_node('sim_gimbal_reference')
    node.set_parameters([Parameter('use_sim_time',value=True)])
    prefix='/simulation/gimbal_reference/'+args.robot
    odom_pub=node.create_publisher(Odometry,prefix+'/odometry',10)
    command_pub=node.create_publisher(ChassisCmd,'/'+args.robot+'/robot_base/chassis_cmd',10)
    state_pub=node.create_publisher(String,'/simulation/frame_diagnostics',10)
    joint={}; latest={}; command={}; previous={}
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def joints(m):
        if 'gimbal_yaw_joint' in m.name:
            i=m.name.index('gimbal_yaw_joint')
            if i<len(m.position) and math.isfinite(m.position[i]):
                joint.update(angle=m.position[i],wall=time.monotonic(),stamp=stamp(m))
    def odometry(m):
        t=stamp(m)
        if not joint or time.monotonic()-joint['wall']>.3:return
        latest.update(wall=time.monotonic())
        # Simulator truth arrives at 1 kHz; navigation needs 100 Hz, diagnostics
        # 10 Hz. Avoid flooding every UI consumer with physics-rate JSON.
        if previous and 0 <= t-previous['t'] < .01:return
        q=m.pose.pose.orientation
        body=Rotation.from_quat([q.x,q.y,q.z,q.w])
        nav=body*Rotation.from_euler('z',joint['angle'])
        p=m.pose.pose.position
        # Gazebo chassis GT is at chassis height, not ground base_footprint.
        position=np.array([p.x,p.y,p.z])-body.apply([0.,0.,.076])
        out=copy.deepcopy(m);out.header.frame_id='map';out.child_frame_id='gimbal_navigation_base'
        out.pose.pose.position.x,out.pose.pose.position.y,out.pose.pose.position.z=map(float,position)
        out.pose.pose.orientation.x,out.pose.pose.orientation.y,out.pose.pose.orientation.z,out.pose.pose.orientation.w=map(float,nav.as_quat())
        linear=angular=np.zeros(3)
        if previous and t>previous['t']:
            dt=t-previous['t']
            linear=nav.inv().apply((position-previous['p'])/dt)
            angular=(previous['r'].inv()*nav).as_rotvec()/dt
        out.twist.twist.linear.x,out.twist.twist.linear.y,out.twist.twist.linear.z=map(float,linear)
        out.twist.twist.angular.x,out.twist.twist.angular.y,out.twist.twist.angular.z=map(float,angular)
        previous.update(t=t,p=position,r=nav)
        odom_pub.publish(out)
        yaw=lambda r:float(math.atan2(r.as_matrix()[1,0],r.as_matrix()[0,0]))
        if t-latest.get('diagnostic_t',-1.) >= .1:
            latest['diagnostic_t']=t
            state_pub.publish(String(data=json.dumps({'source':'Gazebo ground truth, not MCU/LIO',
                'pose':[float(position[0]),float(position[1]),yaw(nav)],
                'chassis_yaw':yaw(body),'gimbal_yaw':yaw(nav),'joint_yaw':joint['angle']})))
    def receive(m):command.update(message=m,wall=time.monotonic())
    def tick():
        out=ChassisCmd();out.type=ChassisCmd.VELOCITY
        now=time.monotonic()
        if (latest and joint and command and now-latest['wall']<.3
                and now-joint['wall']<.3 and now-command['wall']<.25):
            m=command['message'];a=joint['angle'];c,s=math.cos(a),math.sin(a)
            if m.type==ChassisCmd.VELOCITY:
                out.twist.linear.x=c*m.twist.linear.x-s*m.twist.linear.y
                out.twist.linear.y=s*m.twist.linear.x+c*m.twist.linear.y
                out.twist.angular.z=m.twist.angular.z
        command_pub.publish(out)
    node.create_subscription(JointState,'/'+args.robot+'/joint_states',joints,20)
    node.create_subscription(Odometry,'/'+args.robot+'/chassis_odometry_gt',odometry,20)
    node.create_subscription(ChassisCmd,prefix+'/chassis_cmd',receive,10)
    node.create_timer(.02,tick)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        command_pub.publish(ChassisCmd(type=ChassisCmd.VELOCITY))
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
