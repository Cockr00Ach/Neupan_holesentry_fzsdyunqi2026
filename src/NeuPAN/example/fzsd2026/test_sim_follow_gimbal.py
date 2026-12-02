#!/usr/bin/env python3
"""Physical FOLLOW_GIMBAL acceptance; run after starting the remapped bridge.

Example (after sourcing ROS and the workspace):
  NEUPAN_BRIDGE_ARGS='-p chassis_mode:=follow_gimbal -p max_linear_speed:=1.0 \
    -r /red_standard_robot1/robot_base/gimbal_state:=/neupan_test_head_state' \
    ./run_nav.sh --headless
  python3 test_sim_follow_gimbal.py --output validation/2026-12-02/follow_gimbal

Only this observer reads SDF/peer truth. The controller receives own odometry,
PGM and lidar as usual, plus real head state relayed without modification. Head
commands track a slowly changing WORLD heading, rather than a fixed joint angle.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from rmoss_interfaces.msg import ChassisCmd, Gimbal, GimbalCmd
from std_msgs.msg import Empty

from test_sim_arena import ArenaTest, WORLD, obstacles, summarise


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


class FollowTest(ArenaTest):
    def __init__(self, relay_topic, head_rate):
        super().__init__(obstacles(WORLD))
        self.phase, self.phase_started = 'startup',0.
        self.heading_goal = self.heading_command = None
        self.heading_reached_at = None
        self.last_head_pub = None
        self.head_rate = head_rate
        self.joint_yaw = self.head_received_at = None
        self.head_message = None
        self.relay_enabled = True
        self.suppressed_messages = 0
        self.yaw_speed = 0.
        self.world_velocity = np.zeros(2)
        self.wire_type = None
        self.wire_values = [0.,0.,0.]
        self.telemetry, self.command_log, self.protocol_violations = [],[],[]
        self.head_pub = self.create_publisher(GimbalCmd,'/red_standard_robot1/robot_base/gimbal_cmd',10)
        self.relay_pub = self.create_publisher(Gimbal,relay_topic,10)
        self.create_subscription(Gimbal,'/red_standard_robot1/robot_base/gimbal_state',self.on_head,10)
        self.create_subscription(ChassisCmd,'/red_standard_robot1/robot_base/chassis_cmd',self.on_command,10)

    def set_phase(self, phase):
        self.phase, self.phase_started = phase,self.sim

    def set_heading(self, heading):
        self.heading_goal = wrap(heading)
        self.heading_reached_at = None

    def on_head(self, msg):
        if not math.isfinite(msg.yaw):
            return
        self.joint_yaw, self.head_received_at = float(msg.yaw),self.sim
        self.head_message = msg
        if self.relay_enabled:
            self.relay_pub.publish(msg)
        else:
            self.suppressed_messages += 1

    def on_command(self, msg):
        self.wire_type = int(msg.type)
        self.wire_values = [msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z]
        item = {'sim':self.sim,'phase':self.phase,'type':int(msg.type),
                'linear_x':msg.twist.linear.x,'linear_y':msg.twist.linear.y,
                'angular_z':msg.twist.angular.z,'follow_state':self.status.get('follow_state')}
        self.command_log.append(item)
        normal = self.phase in ('preflight','leg_1','leg_2','leg_3','resume')
        # Exclude startup/discovery at a phase boundary, but never quietly count
        # VELOCITY travel as a successful follow-mode run.
        if normal and self.sim-self.phase_started>.8 and msg.type != ChassisCmd.FOLLOW_GIMBAL:
            self.protocol_violations.append(item)

    def publish_head(self):
        if self.pose is None:
            return
        if self.heading_command is None:
            self.heading_command = self.heading_goal = self.pose[2]
        if self.last_head_pub is not None and self.sim-self.last_head_pub < .025:
            return
        dt = .025 if self.last_head_pub is None else min(.1,max(0.,self.sim-self.last_head_pub))
        self.last_head_pub = self.sim
        error = wrap(self.heading_goal-self.heading_command)
        step = float(np.clip(error,-self.head_rate*dt,self.head_rate*dt))
        self.heading_command = wrap(self.heading_command+step)
        if abs(wrap(self.heading_goal-self.heading_command)) < .01:
            self.heading_reached_at = self.sim if self.heading_reached_at is None else self.heading_reached_at
        else:
            self.heading_reached_at = None
        message = GimbalCmd()
        message.yaw_type = message.pitch_type = GimbalCmd.ABSOLUTE_ANGLE
        message.position.yaw = wrap(self.heading_command-self.pose[2])
        message.position.pitch = 0.
        self.head_pub.publish(message)

    def odom(self, msg):
        previous = len(self.rows)
        super().odom(msg)
        self.yaw_speed = float(msg.twist.twist.angular.z)
        c,s = math.cos(self.pose[2]),math.sin(self.pose[2])
        v = msg.twist.twist.linear
        self.world_velocity = np.array([c*v.x-s*v.y,s*v.x+c*v.y])
        if len(self.rows)==previous or self.joint_yaw is None or self.heading_command is None:
            return
        body_yaw = self.pose[2]
        head_world = wrap(body_yaw+self.joint_yaw)
        fresh = self.sim-self.head_received_at < .25
        steady = (fresh and self.relay_enabled and self.status.get('follow_state')=='ready'
                  and self.heading_reached_at is not None and self.sim-self.heading_reached_at>2.
                  and self.sim-self.phase_started>.8
                  and self.phase in ('preflight','leg_1','leg_2','leg_3','resume'))
        mismatch = (abs(wrap(body_yaw-math.atan2(self.world_velocity[1],self.world_velocity[0])))
                    if self.speed>.2 else None)
        self.telemetry.append({'sim':self.sim,'leg':self.leg,'phase':self.phase,
            'body_yaw':body_yaw,'joint_yaw':self.joint_yaw,'head_world_yaw':head_world,
            'head_world_setpoint':self.heading_command,'head_world_goal':self.heading_goal,
            'actual_head_error':wrap(head_world-self.heading_command),
            'actual_body_error':wrap(body_yaw-self.heading_goal),
            'body_vs_motion_angle':mismatch,'actual_yaw_speed':self.yaw_speed,
            'actual_speed':self.speed,'actual_world_vx':self.world_velocity[0],
            'actual_world_vy':self.world_velocity[1],'steady':steady,
            'wire_type':self.wire_type,'wire_x':self.wire_values[0],
            'wire_y':self.wire_values[1],'wire_w':self.wire_values[2],
            'follow_state':self.status.get('follow_state')})


def heading_metrics(rows):
    steady = [r for r in rows if r['steady']]
    distinct = [r for r in steady if r['body_vs_motion_angle'] is not None
                and r['body_vs_motion_angle'] > .35]
    return {'steady_samples':len(steady),'distinct_heading_moving_samples':len(distinct),
            'max_steady_head_error':max((abs(r['actual_head_error']) for r in steady),default=None),
            'max_steady_body_error':max((abs(r['actual_body_error']) for r in steady),default=None),
            'max_actual_yaw_speed':max((abs(r['actual_yaw_speed']) for r in rows),default=0.)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='validation/2026-12-02/follow_gimbal')
    parser.add_argument('--timeout',type=float,default=120.,help='per-goal simulation seconds')
    parser.add_argument('--head-relay',default='/neupan_test_head_state')
    parser.add_argument('--head-rate',type=float,default=.4,help='world heading slew [rad/s], at most .4')
    parser.add_argument('--min-clearance',type=float,default=.25)
    parser.add_argument('--heading-tolerance',type=float,default=.15)
    parser.add_argument('--stale-seconds',type=float,default=1.2)
    args = parser.parse_args(remove_ros_args()[1:])
    if not 0.<args.head_rate<=.4:
        parser.error('--head-rate must be positive and no greater than .4 rad/s')
    if args.head_relay=='/red_standard_robot1/robot_base/gimbal_state':
        parser.error('relay topic must differ from the real head source')
    if args.stale_seconds<1.:
        parser.error('--stale-seconds must be at least one simulation second')
    rclpy.init()
    node = FollowTest(args.head_relay,args.head_rate)
    report = {'passed':False,'legs':[],'phases':{},'parameters':vars(args)}
    wall_deadline = time.monotonic()+(4*args.timeout+90.)*4+60.
    last_clock = None
    last_clock_progress = time.monotonic()

    def spin():
        nonlocal last_clock,last_clock_progress
        rclpy.spin_once(node,timeout_sec=.02)
        node.publish_head()
        if time.monotonic()>wall_deadline:
            raise RuntimeError('follow acceptance wall-clock deadline')
        if last_clock is not None and node.sim<last_clock-.01:
            raise RuntimeError('simulation clock reset during acceptance')
        if last_clock is None or node.sim>last_clock+1e-9:
            last_clock_progress=time.monotonic()
        elif time.monotonic()-last_clock_progress>10.:
            raise RuntimeError('odometry/simulation clock stopped progressing for ten wall seconds')
        last_clock = node.sim
        if node.rows and min(node.rows[-1][6:8])<args.min_clearance:
            raise RuntimeError('insufficient independent static/peer footprint clearance')
        if node.rows and max(abs(v) for v in node.rows[-1][14:16])>.35:
            raise RuntimeError('chassis tipped')
        if abs(node.yaw_speed)>2.6:
            raise RuntimeError('actual chassis yaw speed exceeds physical acceptance limit')
        if node.protocol_violations:
            raise RuntimeError('unexpected non-FOLLOW command during normal follow phase')
        if node.telemetry and node.telemetry[-1]['steady']:
            r=node.telemetry[-1]
            if max(abs(r['actual_head_error']),abs(r['actual_body_error']))>args.heading_tolerance:
                raise RuntimeError('actual steady head/body world-heading error exceeds tolerance')

    def wait_until(predicate, seconds, reason):
        began = node.sim
        while not predicate():
            spin()
            if node.sim-began>seconds:
                raise RuntimeError(reason)

    def run_stale_test():
        node.set_phase('head_stale')
        began=node.sim;before=node.suppressed_messages;stopped=None;first_zero=None
        node.relay_enabled=False
        while node.sim-began<max(2.5,args.stale_seconds+.8):
            spin()
            zero = (node.wire_type==ChassisCmd.VELOCITY and max(map(abs,node.wire_values))<1e-6)
            if zero and first_zero is None:
                first_zero=node.sim
            actual_stopped=(zero and node.speed<.08 and abs(node.yaw_speed)<.08
                            and node.status.get('follow_state')=='gimbal_state_stale')
            stopped=node.sim if actual_stopped and stopped is None else stopped if actual_stopped else None
            if node.sim-began>=args.stale_seconds and stopped is not None and node.sim-stopped>.15:
                break
        else:
            raise RuntimeError('stale head did not stop command and actual chassis on all axes')
        if node.suppressed_messages-before<3:
            raise RuntimeError('stale test did not suppress a live real head-state stream')
        result={'passed':True,'suppressed_real_messages':node.suppressed_messages-before,
                'first_zero_command_after':round(first_zero-began,3),
                'actual_stop_after':round(stopped-began,3),'withheld_seconds':round(node.sim-began,3)}
        node.set_phase('head_restore');node.relay_enabled=True
        node.relay_pub.publish(node.head_message)
        wait_until(lambda:node.status.get('follow_state')=='ready'
                   and node.wire_type==ChassisCmd.FOLLOW_GIMBAL and node.speed>.15,
                   6.,'fresh head state did not restore actual follow travel')
        result['fresh_restore_passed']=True
        report['phases']['stale_head']=result
        node.set_phase('leg_1')

    def run_goal(index,goal,heading,stale=False):
        node.leg=index
        node.set_phase('resume' if index==3 else 'leg_'+str(index+1))
        node.set_heading(heading)
        first_rows,first_head=len(node.rows),len(node.telemetry)
        began=last_report=last_send=node.sim
        node.goal(goal)
        arrived=None;stale_done=not stale
        while node.sim-began<args.timeout:
            spin()
            if node.status.get('mode')=='failed':
                raise RuntimeError('bridge failed: '+str(node.status.get('event')))
            ack=node.status.get('goal')
            if (not ack or math.dist(ack[:2],goal)>.02) and node.sim-last_send>1.:
                node.goal(goal);last_send=node.sim
            if stale and not stale_done and node.sim-began>5. and node.speed>.15:
                run_stale_test();stale_done=True
            distance=math.dist(node.pose[:2],goal)
            stopped=(distance<.4 and node.speed<.08 and node.status.get('mode')=='arrived')
            arrived=node.sim if stopped and arrived is None else arrived if stopped else None
            if arrived is not None and node.sim-arrived>.6:
                h=heading_metrics(node.telemetry[first_head:])
                if h['steady_samples']>=10:
                    if node.wire_type!=ChassisCmd.FOLLOW_GIMBAL or max(map(abs,node.wire_values[:2]))>1e-5:
                        raise RuntimeError('ordinary arrival did not preserve zero-translation FOLLOW')
                    if index<3 and h['distinct_heading_moving_samples']<10:
                        raise RuntimeError('no actual steady travel with heading distinct from motion')
                    if not stale_done:
                        raise RuntimeError('goal reached without executing the head-stale test')
                    metrics=summarise(node.rows[first_rows:],goal,began)
                    metrics.update(passed=True,heading_goal=heading,heading=h,
                                   ordinary_arrival_kept_follow=True)
                    report['legs'].append(metrics)
                    print(json.dumps(metrics),flush=True)
                    return
            if node.sim-last_report>=10.:
                print(json.dumps({'leg':index+1,'goal':goal,'pose':node.pose,
                      'distance':round(distance,2),'mode':node.status.get('mode'),
                      'follow_state':node.status.get('follow_state'),
                      'body_yaw':node.pose[2],'head_world_goal':node.heading_goal}),flush=True)
                last_report=node.sim
        raise RuntimeError('goal '+str(goal)+' timed out without complete actual-motion acceptance')

    try:
        deadline=time.monotonic()+30.
        while (node.pose is None or not node.status or node.joint_yaw is None
               or node.relay_pub.get_subscription_count()<1 or node.pub.get_subscription_count()<1
               or node.head_pub.get_subscription_count()<1):
            spin()
            if time.monotonic()>deadline:
                raise RuntimeError('follow stack/real head source/bridge relay remap unavailable')
        if node.status.get('chassis_mode')!='follow_gimbal':
            raise RuntimeError('bridge chassis_mode is not follow_gimbal')
        if not node.status.get('global_map'):
            raise RuntimeError('full-arena follow acceptance needs the navigation PGM')
        node.leg=0;node.set_phase('preflight');node.set_heading(node.pose[2]+.20)
        begin=len(node.telemetry)
        wait_until(lambda:len([r for r in node.telemetry[begin:] if r['steady']])>=10
                   and node.wire_type==ChassisCmd.FOLLOW_GIMBAL and node.speed<.08,
                   25.,'small-angle stationary head/body following did not settle')
        report['phases']['small_angle']=dict(heading_metrics(node.telemetry[begin:]),passed=True)
        run_goal(0,(15.,0.),-math.pi/4,stale=True)
        run_goal(1,(-15.,0.),math.pi/3)
        run_goal(2,(15.,10.),math.pi/2)

        node.set_phase('cancel_turn_start')
        node.set_heading(wrap(node.pose[2]+.45))
        wait_until(lambda:abs(node.yaw_speed)>.10,12.,'cannot demonstrate real yaw motion before cancel')
        node.set_phase('cancel');cancel_start=node.sim
        node.cancel.publish(Empty())
        wait_until(lambda:node.status.get('mode')=='idle' and node.wire_type==ChassisCmd.VELOCITY
                   and max(map(abs,node.wire_values))<1e-6 and node.speed<.08 and abs(node.yaw_speed)<.08,
                   5.,'cancel did not stop actual chassis and all command axes')
        stopped_after=node.sim-cancel_start
        hold_start=node.sim;headings=[]
        while node.sim-hold_start<2.:
            spin();headings.append(node.pose[2])
            if node.wire_type!=ChassisCmd.VELOCITY or max(map(abs,node.wire_values))>1e-6:
                raise RuntimeError('cancel failed to hold all-axis zero while head commands continued')
        drift=max(abs(wrap(v-headings[0])) for v in headings)
        if drift>.05 or abs(node.joint_yaw)<.10:
            raise RuntimeError('cancel did not hold body heading independently of a displaced real head')
        report['phases']['cancel']={'passed':True,'actual_stop_after':round(stopped_after,3),
                                   'body_heading_drift':round(drift,4),'displaced_joint_yaw':node.joint_yaw}
        run_goal(3,(15.,9.),math.pi/4)
        report['phases']['resume']={'passed':True,'new_goal_restored_follow':True}
        report['passed']=len(report['legs'])==4
    except Exception as exc:
        report['error']=str(exc)
        print('FAIL: '+str(exc),flush=True)
    finally:
        report['protocol_violations']=node.protocol_violations
        report['head_telemetry']=heading_metrics(node.telemetry)
        out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True)
        Path(str(out)+'.json').write_text(json.dumps(report,indent=2)+'\n')
        with open(str(out)+'.csv','w') as stream:
            writer=csv.writer(stream)
            writer.writerow(['leg','sim','x','y','yaw','speed','static_clearance','peer_clearance',
                             'cmd_x','cmd_y','raw_x','raw_y','dune_distance','solve_ms','roll','pitch','map_guard_count'])
            writer.writerows(node.rows)
        for suffix,rows in [('head.csv',node.telemetry),('commands.csv',node.command_log)]:
            with open(str(out)+'.'+suffix,'w') as stream:
                if rows:
                    writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        if rclpy.ok():
            node.cancel.publish(Empty())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps(report),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
