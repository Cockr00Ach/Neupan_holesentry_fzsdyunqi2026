#!/usr/bin/env python3
"""Inject a malformed offset into isolated compiled Point-LIO; never opens devices."""
import json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,PointCloud2
from livox_ros_driver2.msg import CustomMsg
from std_msgs.msg import String
from sensor_config import load_profile
from verify_mid360_pipeline import synthetic_scene
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-09/drift_recheck'

def main():
 if os.environ.get('ROS_DOMAIN_ID')!='72':raise RuntimeError('requires synthetic-only domain 72')
 OUT.mkdir(parents=True,exist_ok=True);rclpy.init();n=rclpy.create_node('native_malformed_frame_test')
 native=[];adapted=[];state={}
 n.create_subscription(Odometry,'/sensors/mid360/aft_mapped_to_init',lambda m:native.append(m),100)
 n.create_subscription(Odometry,'/robot/odometry',lambda m:adapted.append(m),100)
 n.create_subscription(String,'/robot/sensors/status',lambda m:state.update(json.loads(m.data)),10)
 pubs=[n.create_publisher(t,topic,qos_profile_sensor_data) for t,topic in [(CustomMsg,'/sensors/mid360/livox/lidar'),(PointCloud2,'/sensors/mid360/livox/lidar/pointcloud'),(Imu,'/sensors/mid360/livox/imu')]]
 custom,cloud,imu,scene,_=synthetic_scene(load_profile(ROOT/'config/mid360.yaml'))
 last_cloud=last_imu=0.;injected=False
 def spin(seconds,malformed=False):
  nonlocal last_cloud,last_imu,injected
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   t=time.monotonic();stamp=n.get_clock().now().to_msg()
   if t-last_imu>=.005:
    last_imu=t;imu.header.stamp=stamp;pubs[2].publish(imu)
   if t-last_cloud>=.02:
    last_cloud=t;custom.header.stamp=cloud.header.stamp=stamp
    custom.timebase=stamp.sec*10**9+stamp.nanosec
    old=custom.points[-1].offset_time
    if malformed and not injected:custom.points[-1].offset_time=1382714923;injected=True
    pubs[0].publish(custom);custom.points[-1].offset_time=old;pubs[1].publish(cloud)
   rclpy.spin_once(n,timeout_sec=.001)
 report={'passed':False,'synthetic_inputs':True,'driver_started':False,'controller_started':False}
 log=(OUT/'native_malformed.log').open('w')
 child=subprocess.Popen(['ros2','launch','fzsd_sentry_hardware','mid360_lio.launch.py','start_driver:=false','config_file:='+str(ROOT/'config/mid360.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  deadline=time.monotonic()+30
  while len(native)<8 or len(adapted)<8:
   spin(.1)
   if child.poll() is not None or time.monotonic()>deadline:raise RuntimeError('native input did not initialize')
  before=len(native);spin(.2,True);spin(.5)
  stopped=len(native);adapted_stopped=len(adapted);spin(.6)
  if stopped!=len(native) or adapted_stopped!=len(adapted):raise RuntimeError('malformed native frame did not stop subsequent pose outputs')
  if state.get('native_input_fault')!='invalid_lidar_point_time_span':raise RuntimeError('native fault did not reach adapter health')
  if state.get('ready'):raise RuntimeError('adapter remained ready with no new native poses')
  log.flush();text=(OUT/'native_malformed.log').read_text()
  if 'invalid_lidar_point_time_span' not in text:raise RuntimeError('expected native point-time fault missing')
  report.update(passed=True,initialized_native_messages=before,native_messages_after_latch=stopped,valid_frames_cannot_clear_fault=True,malformed_offset_ns=1382714923,final_sensor_status=state)
 except Exception as error:report['error']=str(error)
 finally:
  if child.poll() is None:
   os.killpg(child.pid,signal.SIGINT)
   try:child.wait(timeout=6)
   except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
  log.close();n.destroy_node();rclpy.shutdown();(OUT/'native_malformed.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
 return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
