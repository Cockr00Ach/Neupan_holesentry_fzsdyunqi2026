#!/usr/bin/env python3
"""Isolated synthetic ROS test of the gimbal reference and gyro fault latch."""
import json, math, os, signal, subprocess, time
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from fzsd_sentry_hardware.geometry import fixed_mount, inverse, lio_extrinsic, transform
from fzsd_sentry_hardware.gimbal_geometry import mount_chain
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-07/gimbal_navigation'

def main():
 if os.environ.get('ROS_DOMAIN_ID')!='68':raise RuntimeError('Requires isolated ROS_DOMAIN_ID=68')
 OUT.mkdir(parents=True,exist_ok=True)
 report={'passed':False,'synthetic_inputs':True,'physical_hardware_tested':False,'controller_started':False}
 rclpy.init();node=rclpy.create_node('verify_gimbal_adapter')
 op=node.create_publisher(Odometry,'/sensors/mid360/aft_mapped_to_init',20)
 ip=node.create_publisher(Imu,'/sensors/mid360/livox/imu',qos_profile_sensor_data)
 cp=node.create_publisher(PointCloud2,'/sensors/mid360/livox/lidar/pointcloud',qos_profile_sensor_data)
 received=[];clouds=[];status={}
 node.create_subscription(Odometry,'/robot/odometry',lambda m:received.append(m),100)
 node.create_subscription(PointCloud2,'/robot/lidar/points',lambda m:clouds.append(m),qos_profile_sensor_data)
 node.create_subscription(String,'/robot/sensors/status',lambda m:status.update(json.loads(m.data)),10)
 reference=ROOT/'config/gimbal_mount_reference.urdf'
 gl=fixed_mount(reference,'gimbal_yaw','front_mid360')
 il=lio_extrinsic(ROOT/'config/point_lio_mid360.yaml')
 ni=fixed_mount(ROOT/'config/mid360_gimbal_navigation.urdf','gimbal_navigation_base','front_mid360')@inverse(il)
 log=(OUT/'gimbal_adapter.log').open('w')
 args=['ros2','run','fzsd_sentry_hardware','sensor_adapter','--ros-args']
 params={'mount_urdf':str(ROOT/'config/mid360_gimbal_navigation.urdf'),'point_lio_config':str(ROOT/'config/point_lio_mid360.yaml'),'base_frame':'gimbal_navigation_base','reference_mode':'gimbal','self_filter_yaw_swept':True,'require_inertial_rotation_check':True}
 for key,value in params.items():args+=['-p',key+':='+str(value).lower() if isinstance(value,bool) else key+':='+str(value)]
 child=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 last=0.;start=time.monotonic();base_yaw=0.;fault_start=None;expect={}
 def spin(seconds,drift=False):
  nonlocal last,base_yaw,fault_start
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   now=node.get_clock().now().nanoseconds*1e-9;t=now-.02;elapsed=time.monotonic()-start
   gyro=Imu();gyro.header.frame_id='mid360_imu';gyro.header.stamp=node.get_clock().now().to_msg()
   rate=0. if drift else .35
   g=.35*elapsed if not drift else base_yaw+2.*(time.monotonic()-fault_start)
   c=-.8*math.sin(elapsed)
   bc=transform((1.,-2.,0.),Rotation.from_euler('z',c).as_quat())
   cg=mount_chain(reference,'base_footprint','gimbal_yaw',{'gimbal_yaw_joint':g-c})
   pose=bc@cg@gl@inverse(il)
   omega=pose[:3,:3].T@np.array([0.,0.,rate])
   gyro.angular_velocity.x,gyro.angular_velocity.y,gyro.angular_velocity.z=map(float,omega);ip.publish(gyro)
   if time.monotonic()-last>.02:
    last=time.monotonic();m=Odometry();m.header.frame_id='camera_init';m.child_frame_id='body';m.header.stamp=rclpy.time.Time(nanoseconds=int(t*1e9)).to_msg()
    p=m.pose.pose.position;p.x,p.y,p.z=map(float,pose[:3,3])
    q=m.pose.pose.orientation;q.x,q.y,q.z,q.w=map(float,Rotation.from_matrix(pose[:3,:3]).as_quat())
    v=pose[:3,:3].T@np.cross([0,0,rate],pose[:3,3]-[1,-2,0])
    m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z=map(float,v)
    m.twist.twist.angular.x,m.twist.twist.angular.y,m.twist.twist.angular.z=map(float,omega)
    expect[(m.header.stamp.sec,m.header.stamp.nanosec)]=g;op.publish(m)
    cloud=PointCloud2();cloud.header=m.header;cloud.header.frame_id='front_mid360';cloud.height=1;cloud.width=2;cloud.point_step=12;cloud.row_step=24
    cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
    cloud.data=np.array([[2.,0.,0.],[0.,0.,0.]],dtype='<f4').tobytes();cp.publish(cloud)
   rclpy.spin_once(node,timeout_sec=.003)
   if not drift:base_yaw=g
 try:
  deadline=time.monotonic()+15
  while len(received)<30 or not clouds or not status.get('ready'):
   spin(.1)
   if child.poll() is not None or time.monotonic()>deadline:raise RuntimeError('gimbal adapter did not become ready')
  spin(2.)
  errors=[];heading=[];speeds=[]
  for m in received:
   p=m.pose.pose.position;q=m.pose.pose.orientation;r=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
   errors.append(np.linalg.norm(np.array([p.x,p.y,p.z])-[1,-2,0]))
   expected=expect[(m.header.stamp.sec,m.header.stamp.nanosec)];heading.append(abs(math.atan2(math.sin(math.atan2(r[1,0],r[0,0])-expected),math.cos(math.atan2(r[1,0],r[0,0])-expected))))
   v=m.twist.twist.linear;speeds.append(np.linalg.norm([v.x,v.y,v.z]))
   if m.child_frame_id!='gimbal_navigation_base':raise RuntimeError('wrong reference frame')
  report.update(max_center_error_m=max(errors),max_heading_error_rad=max(heading),max_false_center_speed=max(speeds),valid_odometry_samples=len(received))
  if max(errors)>1e-6 or max(heading)>1e-6 or max(speeds)>1e-6:raise RuntimeError('independent gimbal/chassis transform failed')
  fault_start=time.monotonic();spin(2.,drift=True)
  if status.get('motion_fault')!='lio_rotation_disagrees_with_raw_imu':raise RuntimeError('stationary gyro vs false LIO yaw did not latch fault')
  before=(len(received),len(clouds));spin(.6,drift=True)
  if before!=(len(received),len(clouds)) or status.get('ready'):raise RuntimeError('fault continued publishing navigation inputs')
  report.update(passed=True,inertial_fault_latched=True,outputs_stopped=True,final_status=status)
 except Exception as error:report['error']=str(error)
 finally:
  if child.poll() is None:
   os.killpg(child.pid,signal.SIGINT)
   try:child.wait(timeout=6)
   except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
  log.close();node.destroy_node();rclpy.shutdown()
  (OUT/'gimbal_adapter.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
 return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
