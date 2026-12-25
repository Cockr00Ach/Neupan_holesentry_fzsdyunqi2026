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
from nav_msgs.msg import Odometry,Path
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rmoss_interfaces.msg import ChassisCmd, GimbalCmd
from travel_heading import TravelHeading, wrap, corridor_direction
from scipy.spatial.transform import Rotation
from processes import living


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot',default='red_standard_robot1')
    parser.add_argument('--follow-travel',action='store_true',help='Gazebo only: turn gimbal and chassis towards commanded travel')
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
    joint={}; latest={}; command={}; previous={};route={};navigation={}
    heading=TravelHeading();tick_time={}
    gimbal_pub=node.create_publisher(GimbalCmd,'/'+args.robot+'/robot_base/gimbal_cmd',10) if args.follow_travel else None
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
        # Simulator truth arrives at 1 kHz. The navigation bridge and heading
        # servo run at 10/50 Hz, so retaining 50 Hz is enough for the simulated
        # feedback path and avoids spending a full CPU core on repeated scipy
        # pose conversions.
        if previous and 0 <= t-previous['t'] < .02:return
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
        latest.update(nav_yaw=math.atan2(nav.as_matrix()[1,0],nav.as_matrix()[0,0]),
                      body_yaw=math.atan2(body.as_matrix()[1,0],body.as_matrix()[0,0]),position=position[:2])
        odom_pub.publish(out)
        yaw=lambda r:float(math.atan2(r.as_matrix()[1,0],r.as_matrix()[0,0]))
        if t-latest.get('diagnostic_t',-1.) >= .1:
            latest['diagnostic_t']=t
            state_pub.publish(String(data=json.dumps({'source':'Gazebo ground truth, not MCU/LIO',
                'pose':[float(position[0]),float(position[1]),yaw(nav)],
                'chassis_yaw':yaw(body),'gimbal_yaw':yaw(nav),'joint_yaw':joint['angle'],
                'travel_heading_enabled':args.follow_travel,'travel_heading_target':heading.yaw,'travel_heading_rate':heading.rate,
                'heading_translation_scale':tick_time.get('translation_scale',1.),
                'applied_command_world':tick_time.get('applied_world',[0.,0.])})))
    def receive(m):command.update(message=m,wall=time.monotonic())
    def tick():
        out=ChassisCmd();out.type=ChassisCmd.VELOCITY
        tick_time['translation_scale']=1.
        now=time.monotonic()
        if (latest and joint and command and now-latest['wall']<.3
                and now-joint['wall']<.3 and now-command['wall']<.25):
            m=command['message'];a=joint['angle'];c,s=math.cos(a),math.sin(a)
            if m.type==ChassisCmd.VELOCITY:
                if args.follow_travel:
                    yaw=latest['nav_yaw'];cy,sy=math.cos(yaw),math.sin(yaw)
                    world=(cy*m.twist.linear.x-sy*m.twist.linear.y,
                           sy*m.twist.linear.x+cy*m.twist.linear.y)
                    dt=min(.1,max(.001,now-tick_time.get('last',now-.02)))
                    direction=world
                    corridor=navigation.get('corridor')
                    if (corridor and corridor.get('bilateral',False)
                            and now-navigation.get('wall',0)<.5 and route.get('xy')):
                        direction=corridor_direction(world,latest['position'],route['xy'])
                    target=heading.update(direction,yaw,dt)
                    g=GimbalCmd();g.yaw_type=GimbalCmd.RELATIVE_ANGLE
                    g.position.yaw=wrap(target-yaw);g.pitch_type=GimbalCmd.ABSOLUTE_ANGLE
                    gimbal_pub.publish(g)
                    if math.hypot(*world)>=.10:
                        # Simulation truth permits a body-heading servo with
                        # feedforward; no such chassis yaw is invented on hardware.
                        scale=min(heading.translation_scale(world,yaw),
                                  heading.translation_scale(world,latest['body_yaw']))
                        tick_time['translation_scale']=scale
                        out.twist.linear.x=scale*(c*m.twist.linear.x-s*m.twist.linear.y)
                        out.twist.linear.y=scale*(s*m.twist.linear.x+c*m.twist.linear.y)
                        desired=max(-2.,min(2.,heading.rate+4.*wrap(target-latest['body_yaw'])))
                        previous_rate=tick_time.get('yaw_rate',0.)
                        out.twist.angular.z=previous_rate+max(-4.*dt,min(4.*dt,desired-previous_rate))
                        tick_time['yaw_rate']=out.twist.angular.z
                    else:
                        tick_time['yaw_rate']=0.
                        out.twist.linear.x=c*m.twist.linear.x-s*m.twist.linear.y
                        out.twist.linear.y=s*m.twist.linear.x+c*m.twist.linear.y
                else:
                    out.twist.linear.x=c*m.twist.linear.x-s*m.twist.linear.y
                    out.twist.linear.y=s*m.twist.linear.x+c*m.twist.linear.y
                    out.twist.angular.z=m.twist.angular.z
        elif args.follow_travel and 'nav_yaw' in latest:
            heading.update((0.,0.),latest['nav_yaw'],.02)
            tick_time['yaw_rate']=0.
            g=GimbalCmd();g.yaw_type=GimbalCmd.RELATIVE_ANGLE;g.position.yaw=0.
            gimbal_pub.publish(g)
        tick_time['last']=now
        body_yaw=latest.get('body_yaw',0.);cy,sy=math.cos(body_yaw),math.sin(body_yaw)
        tick_time['applied_world']=[cy*out.twist.linear.x-sy*out.twist.linear.y,sy*out.twist.linear.x+cy*out.twist.linear.y]
        command_pub.publish(out)
    node.create_subscription(JointState,'/'+args.robot+'/joint_states',joints,20)
    node.create_subscription(Odometry,'/'+args.robot+'/chassis_odometry_gt',odometry,20)
    node.create_subscription(ChassisCmd,prefix+'/chassis_cmd',receive,10)
    if args.follow_travel:
        def path(m):route.update(xy=[(p.pose.position.x,p.pose.position.y) for p in m.poses])
        def status(m):navigation.update(corridor=json.loads(m.data).get('corridor'),wall=time.monotonic())
        node.create_subscription(Path,'/neupan_global_path',path,10)
        node.create_subscription(String,'/neupan_status',status,10)
    node.create_timer(.02,tick)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        command_pub.publish(ChassisCmd(type=ChassisCmd.VELOCITY))
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
