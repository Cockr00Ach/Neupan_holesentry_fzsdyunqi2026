#!/usr/bin/env python3
"""Physical drive acceptance: low speed, stop, reversal and a rotated chassis.

Start ``bash run_sim.sh --world big_arena --wait --nav-only --no-bridge`` first.
This observer publishes ChassisCmd.VELOCITY directly; it refuses another command
publisher. It does not start ROS/Gazebo processes or modify controller settings.
World-velocity accuracy is measured from odometry position differences, rather
than treating the requested command as motion. SDF geometry is observer-only.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rmoss_interfaces.msg import ChassisCmd

from test_sim_arena import ArenaTest, WORLD, obstacles


COMMAND_TOPIC = '/red_standard_robot1/robot_base/chassis_cmd'
ODOMETRY_TOPIC = '/red_standard_robot1/chassis_odometry_gt'
ARENA_HEADER = ['leg','sim','x','y','yaw','speed','static_clearance','peer_clearance',
                'cmd_x','cmd_y','raw_x','raw_y','dune_distance','solve_ms','roll','pitch',
                'map_guard_count']
TELEMETRY_HEADER = ['phase','sim','x','y','yaw','body_vx','body_vy','world_vx','world_vy',
                    'actual_wz','requested_world_vx','requested_world_vy','requested_wz',
                    'published_body_vx','published_body_vy']


def wrapped(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


class DriveObserver(ArenaTest):
    def __init__(self):
        super().__init__(obstacles(WORLD))
        self.command = self.create_publisher(ChassisCmd,COMMAND_TOPIC,10)
        self.requested_world = np.zeros(2)
        self.requested_wz = 0.
        self.published_body = np.zeros(2)
        self.telemetry = []
        self.last_odom_wall = None
        self.actual_wz = 0.
        self.next_command = -1.

    def odom(self,msg):
        before = len(self.rows)
        super().odom(msg)
        self.last_odom_wall = time.monotonic()
        self.actual_wz = float(msg.twist.twist.angular.z)
        if len(self.rows)==before:
            return
        yaw = self.pose[2]
        c,s = math.cos(yaw),math.sin(yaw)
        v = msg.twist.twist.linear
        self.telemetry.append([self.leg,self.sim,*self.pose,float(v.x),float(v.y),
            c*v.x-s*v.y,s*v.x+c*v.y,self.actual_wz,*self.requested_world,
            self.requested_wz,*self.published_body])

    def publish_command(self,force=False):
        if self.pose is None or (not force and self.sim<self.next_command):
            return
        c,s = math.cos(self.pose[2]),math.sin(self.pose[2])
        vx,vy = self.requested_world
        self.published_body = np.array([c*vx+s*vy,-s*vx+c*vy])
        message = ChassisCmd()
        message.type = ChassisCmd.VELOCITY
        message.twist.linear.x,message.twist.linear.y = map(float,self.published_body)
        message.twist.angular.z = float(self.requested_wz)
        self.command.publish(message)
        self.next_command = self.sim+.05
        self.status = {'cmd':self.published_body.tolist(),
                       'raw_action':self.requested_world.tolist()}

    def stop(self):
        self.requested_world = np.zeros(2)
        self.requested_wz = 0.
        self.publish_command(force=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='validation/low_speed_drive')
    parser.add_argument('--min-clearance',type=float,default=.25)
    parser.add_argument('--low-tolerance',type=float,default=.04,help='steady world-velocity error [m/s]')
    parser.add_argument('--fast-tolerance',type=float,default=.15,help='steady world-velocity error [m/s]')
    args = parser.parse_args()
    if not (args.min_clearance>0 and 0<args.low_tolerance<.15 and 0<args.fast_tolerance<2.):
        parser.error('clearance/tolerances must be positive and below requested speed')
    out = Path(args.output)
    out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init()
    node = DriveObserver()
    report = {'passed':False,'phases':[], 'command_source':COMMAND_TOPIC,
              'odometry_source':ODOMETRY_TOPIC,
              'command_mode':'ChassisCmd.VELOCITY; world request rotated into current chassis frame',
              'measurement':'world position differences over the final 1 s; odometry twist checked separately',
              'units':{'speed':'m/s','angular_speed':'rad/s','distance':'m','time':'simulation seconds'},
              'max_command_speed_m_s':2.,'minimum_clearance_m':args.min_clearance}
    deadline = time.monotonic()+500.
    phase_id = -1
    last_graph_check = -1.

    def spin():
        nonlocal last_graph_check
        rclpy.spin_once(node,timeout_sec=.01)
        if time.monotonic()>deadline:
            raise RuntimeError('bench wall-clock deadline')
        if node.last_odom_wall is not None and time.monotonic()-node.last_odom_wall>2.:
            raise RuntimeError('odometry became stale; stopped direct commands')
        if node.rows:
            if min(node.rows[-1][6:8])<args.min_clearance:
                raise RuntimeError('independent chassis clearance below acceptance threshold')
            if max(abs(v) for v in node.rows[-1][14:16])>.35:
                raise RuntimeError('chassis tilt exceeds 20 degrees')
        if node.sim-last_graph_check>=1.:
            last_graph_check = node.sim
            if len(node.get_publishers_info_by_topic(COMMAND_TOPIC))>1:
                raise RuntimeError('another chassis command publisher is active; use --no-bridge')
            if node.get_publishers_info_by_topic('/neupan_status'):
                raise RuntimeError('NeuPAN is active; direct drive acceptance requires --no-bridge')
        node.publish_command()

    def phase(name,world_velocity=(0.,0.),wz=0.,seconds=4.):
        nonlocal phase_id
        phase_id += 1
        node.leg = phase_id
        node.requested_world = np.asarray(world_velocity,dtype=float)
        node.requested_wz = float(wz)
        began = node.sim
        first = len(node.telemetry)
        position = np.asarray(node.pose[:2])
        node.publish_command(force=True)
        while node.sim-began<seconds:
            spin()
        rows = np.asarray(node.telemetry[first:])
        if len(rows)<6:
            raise RuntimeError('insufficient actual motion samples for '+name)
        steady = rows[rows[:,1]>=began+seconds-min(1.,seconds*.4)]
        if len(steady)<3 or steady[-1,1]-steady[0,1]<.25:
            raise RuntimeError('insufficient steady-state sample duration for '+name)
        actual = (steady[-1,2:4]-steady[0,2:4])/(steady[-1,1]-steady[0,1])
        twist = np.median(steady[:,7:9],axis=0)
        command = np.asarray(world_velocity,dtype=float)
        speed = float(np.linalg.norm(command))
        error = float(np.linalg.norm(actual-command))
        tolerance = args.fast_tolerance if speed>1. else args.low_tolerance
        displacement = np.asarray(node.pose[:2])-position
        metrics = {'name':name,'id':phase_id,'requested_world_velocity':command.tolist(),
                   'requested_wz':wz,'sim_seconds':round(node.sim-began,3),
                   'actual_world_velocity':actual.tolist(),'twist_world_velocity':twist.tolist(),
                   'velocity_error':round(error,5),'displacement':displacement.tolist(),
                   'final_speed':round(node.speed,5),'final_wz':round(node.actual_wz,5),
                   'final_yaw':round(node.pose[2],5),'passed':False}
        report['phases'].append(metrics)
        if speed:
            cosine = float(np.dot(actual,command)/max(1e-12,np.linalg.norm(actual)*speed))
            direction_error = math.degrees(math.acos(max(-1.,min(1.,cosine))))
            metrics['direction_error_degrees'] = round(direction_error,3)
            metrics['velocity_tolerance'] = tolerance
            if error>tolerance:
                raise RuntimeError(name+': measured world velocity misses requested speed/direction')
            if np.linalg.norm(actual-twist)>.03:
                raise RuntimeError(name+': pose-derived velocity disagrees with rotated odometry twist')
            if direction_error>15.:
                raise RuntimeError(name+': actual translation is misdirected')
            progress = float(np.dot(displacement,command/speed))
            metrics['forward_progress'] = round(progress,5)
            if progress<speed*seconds*.45:
                raise RuntimeError(name+': insufficient actual travel; command does not count as motion')
            if float(rows[:,5:7].__array__().shape[0])<1:
                raise RuntimeError('empty velocity history')
            if np.linalg.norm(rows[:,7:9],axis=1).max()>speed+(.25 if speed>1. else .12):
                raise RuntimeError(name+': excessive transient speed overshoot')
        elif not wz:
            tail_speed = np.linalg.norm(steady[:,7:9],axis=1)
            metrics['tail_max_speed'] = round(float(tail_speed.max()),5)
            metrics['coast_metres'] = round(float(np.linalg.norm(displacement)),5)
            metrics['tail_drift_metres'] = round(float(np.linalg.norm(steady[-1,2:4]-steady[0,2:4])),5)
            limit = .45 if report.get('previous_speed',0.)>1. else .08
            if node.speed>=.03 or tail_speed.max()>=.03 or abs(node.actual_wz)>=.04:
                raise RuntimeError(name+': robot did not stop all axes')
            if np.linalg.norm(displacement)>limit or metrics['tail_drift_metres']>.01:
                raise RuntimeError(name+': excessive coast or parking drift')
        metrics['passed'] = True
        report['previous_speed'] = speed
        print(json.dumps(metrics),flush=True)
        return metrics

    try:
        ready = time.monotonic()+30.
        while node.pose is None or node.command.get_subscription_count()<1:
            spin()
            if time.monotonic()>ready:
                raise RuntimeError('physical base or odometry unavailable')
        if not (-16.<node.pose[0]<-14. and abs(node.pose[1])<1. and abs(wrapped(node.pose[2]))<.15):
            raise RuntimeError('bench requires the red big_arena spawn (-15,0,0)')
        # Give DDS discovery time to reveal any competing controller before moving.
        phase('initial_stop',seconds=1.)
        commands=[('forward_015',(.15,0.)),('lateral_015',(0.,.15)),
                  ('diagonal_030',(.3/math.sqrt(2),.3/math.sqrt(2))),
                  ('reverse_030',(-.3,0.))]
        for name,command in commands:
            phase('yaw0_'+name,command)
            phase('stop_after_'+name,seconds=1.)

        phase_id += 1
        node.leg = phase_id
        node.requested_world = np.zeros(2)
        node.requested_wz = .6
        began,yaw_before,last_yaw,turned = node.sim,node.pose[2],node.pose[2],0.
        node.publish_command(force=True)
        while turned<math.pi-.04:
            spin()
            turned += wrapped(node.pose[2]-last_yaw)
            last_yaw = node.pose[2]
            if node.sim-began>10.:
                raise RuntimeError('chassis could not rotate close to pi within 10 simulation seconds')
        rotation={'name':'rotate_near_pi','id':phase_id,'requested_wz':.6,
                  'turned_radians':turned,'sim_seconds':node.sim-began,'passed':True}
        report['phases'].append(rotation)
        phase('stop_rotation',seconds=1.)
        rotation['final_heading_error']=abs(wrapped(node.pose[2]-yaw_before-math.pi))
        if rotation['final_heading_error']>.15:
            rotation['passed']=False
            raise RuntimeError('rotation did not settle near the intended pi heading')

        for name,command in commands[:3]:
            phase('yawpi_'+name,command)
            phase('yawpi_stop_after_'+name,seconds=1.)
        phase('fast_world_south_200',(0.,-2.),seconds=3.)
        phase('stop_after_fast',seconds=1.)
        report['passed']=True
        report['min_static_clearance']=min(row[6] for row in node.rows)
        report['min_peer_clearance']=min(row[7] for row in node.rows)
        report['max_tilt_degrees']=max(max(abs(row[14]),abs(row[15])) for row in node.rows)*180/math.pi
    except (Exception,KeyboardInterrupt) as exc:
        report['error']=str(exc) or type(exc).__name__
        print('FAIL: '+report['error'],flush=True)
    finally:
        if rclpy.ok() and node.pose is not None:
            node.stop()
            until=time.monotonic()+.3
            while rclpy.ok() and time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.02)
                node.publish_command(force=True)
        report.pop('previous_speed',None)
        Path(str(out)+'.json').write_text(json.dumps(report,indent=2)+'\n')
        for suffix,header,rows in [('.csv',ARENA_HEADER,node.rows),
                                   ('.telemetry.csv',TELEMETRY_HEADER,node.telemetry)]:
            with open(str(out)+suffix,'w') as stream:
                writer=csv.writer(stream);writer.writerow(header);writer.writerows(rows)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps({'passed':report['passed'],'output':str(out),
                      'phases':len(report['phases']),'error':report.get('error')}),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
