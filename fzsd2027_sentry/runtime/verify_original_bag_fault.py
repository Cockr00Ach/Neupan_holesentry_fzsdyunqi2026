#!/usr/bin/env python3
"""Replay only raw sensors from a field bag into isolated native Point-LIO.

No original commands, goals, odometry or transforms are replayed. Original
source timestamps stay unchanged, so adapter wall-time readiness is not tested.
"""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
ROOT=Path(__file__).resolve().parents[1]
RAW=['/sensors/mid360/livox/lidar','/sensors/mid360/livox/lidar/pointcloud','/sensors/mid360/livox/imu']


def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('bag',type=Path);parser.add_argument('--out',type=Path,required=True);a=parser.parse_args()
 if os.environ.get('ROS_DOMAIN_ID')!='75':raise RuntimeError('original-sensor replay requires isolated ROS domain75')
 if not (a.bag/'metadata.yaml').is_file():raise RuntimeError('original bag metadata missing')
 a.out.mkdir(parents=True,exist_ok=True);rclpy.init();n=rclpy.create_node('verify_original_bag_input_fault');odom=[];health={};fault_at=None
 def receive(m):
  p=m.pose.pose.position;v=m.twist.twist.linear
  odom.append((time.monotonic(),[p.x,p.y,p.z],float(np.linalg.norm([v.x,v.y,v.z]))))
 def state(m):
  nonlocal fault_at
  health.update(json.loads(m.data))
  if health.get('fault') and fault_at is None:fault_at=time.monotonic()
 n.create_subscription(Odometry,'/sensors/mid360/aft_mapped_to_init',receive,100)
 n.create_subscription(String,'/sensors/mid360/input_health',state,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 logs=[];children=[]
 def launch(name,cmd):
  log=(a.out/(name+'.log')).open('w');logs.append(log);p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);return p
 def spin(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
 report={'passed':False,'original_bag':str(a.bag.resolve()),'ros_domain_id':75,'topics_replayed':RAW,'original_source_timestamps_preserved':True,'physical_driver_started':False,'controller_started':False,'commands_goals_and_estimated_poses_replayed':False,'adapter_readiness_tested':False}
 try:
  native=launch('native',['ros2','launch','fzsd_sentry_hardware','mid360_lio.launch.py','start_driver:=false','config_file:='+str(ROOT/'config/mid360.yaml')]);end=time.monotonic()+20
  while not health:
   spin(.1)
   if native.poll() is not None or time.monotonic()>end:raise RuntimeError('native input-health publisher not initialized')
  player=launch('raw_playback',['ros2','bag','play',str(a.bag),'--disable-keyboard-controls','--rate','1.0','--read-ahead-queue-size','1000','--topics',*RAW]);start=time.monotonic()
  while fault_at is None and time.monotonic()-start<35:
   spin(.1)
   if native.poll() is not None:raise RuntimeError('native process exited')
   if player.poll() is not None:break
  if fault_at is None:raise RuntimeError('original discontinuity did not latch native health')
  before=[r for r in odom if r[0]<fault_at]
  if len(before)<5:raise RuntimeError('not enough healthy native output before the real discontinuity')
  spin(.4);stopped=len(odom);spin(1.2)
  if len(odom)!=stopped:raise RuntimeError('native estimator resumed after field discontinuity')
  peak=max(r[2] for r in odom)
  if peak>5. or any(np.linalg.norm(r[1])>20 for r in odom):raise RuntimeError('native output diverged despite input fault checks')
  report.update(passed=True,fault=health['fault'],native_messages_before_fault=len(before),native_messages_total=len(odom),peak_native_speed=peak,fault_seconds_after_playback_start=fault_at-start,healthy_inputs_after_fault_cannot_resume=True)
 except Exception as e:report['error']=str(e)
 finally:
  for p in reversed(children):
   if p.poll() is None:
    # ros2 launch forwards SIGINT to its children itself. Signalling its whole
    # process group as well delivers shutdown twice to the native middleware.
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=6)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  for log in logs:log.close()
  native_log=a.out/'native.log'
  if native_log.exists():
   import re
   report['clean_native_shutdown']=bool(re.search(r'\[pointlio_mapping-\d+\]: process has finished cleanly',native_log.read_text()))
   if report['passed'] and not report['clean_native_shutdown']:
    report.update(passed=False,error='native estimator did not shut down cleanly')
  n.destroy_node();rclpy.shutdown();(a.out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
 return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
