#!/usr/bin/env python3
"""Synthetic recorder acceptance in domain 70; never run on physical control domain."""
import json,os,signal,sqlite3,subprocess,sys,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,PointCloud2,PointField
from geometry_msgs.msg import Twist,TransformStamped
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from livox_ros_driver2.msg import CustomMsg,CustomPoint
import yaml
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-09/recording'

def main():
 if os.environ.get('ROS_DOMAIN_ID')!='70':raise RuntimeError('Synthetic-only test requires ROS_DOMAIN_ID=70')
 OUT.mkdir(parents=True,exist_ok=True);folder=ROOT/'recordings'/('recorder_test_'+str(time.time_ns()))
 report={'passed':False,'synthetic_inputs':True,'physical_hardware_tested':False}
 rclpy.init();node=rclpy.create_node('verify_robot_recording_fixture')
 pubs={}
 for t,cls,qos in [('/sensors/mid360/livox/imu',Imu,qos_profile_sensor_data),('/sensors/mid360/livox/lidar',CustomMsg,qos_profile_sensor_data),('/sensors/mid360/livox/lidar/pointcloud',PointCloud2,qos_profile_sensor_data),('/robot/lidar/points',PointCloud2,qos_profile_sensor_data),('/sensors/mid360/aft_mapped_to_init',Odometry,10),('/robot/odometry',Odometry,10),('/red_standard_robot1/cmd_vel',Twist,10),('/neupan_status',String,10),('/robot/sensors/status',String,10)]:pubs[t]=node.create_publisher(cls,t,qos)
 native_health=node.create_publisher(String,'/sensors/mid360/input_health',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 native_health.publish(String(data='{"state":"fault","fault":"imu_source_gap"}'))
 static=node.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='recording_fixture';tf.transform.rotation.w=1.;static.publish(TFMessage(transforms=[tf]))
 with (OUT/'test.log').open('w') as log:
  child=subprocess.Popen([str(ROOT/'record_robot.sh'),'--out',str(folder),'--seconds','30','--note','synthetic test: Ctrl+C and late topic','--topic','/recording_fixture/late'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  start=time.monotonic();late=None;control_publishers=set()
  try:
   while time.monotonic()-start<9.:
    now=node.get_clock().now().to_msg()
    m=Imu();m.header.stamp=now;m.header.frame_id='mid360_imu';m.angular_velocity.z=.25;m.linear_acceleration.z=1.;pubs['/sensors/mid360/livox/imu'].publish(m)
    custom=CustomMsg();custom.header=m.header;custom.header.frame_id='front_mid360';custom.timebase=123456789;custom.point_num=2;custom.lidar_id=1
    custom.points=[CustomPoint(x=1.25,y=.2,z=.3,reflectivity=20,tag=0x10,line=0),CustomPoint(x=2.,y=.3,z=.4,reflectivity=30,tag=0x10,line=1)]
    pubs['/sensors/mid360/livox/lidar'].publish(custom)
    cloud=PointCloud2();cloud.header=custom.header;cloud.height=1;cloud.width=2;cloud.point_step=12;cloud.row_step=24;cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
    import struct
    cloud.data=struct.pack('<6f',1.25,.2,.3,2.,.3,.4)
    pubs['/sensors/mid360/livox/lidar/pointcloud'].publish(cloud);cloud.header.frame_id='neupan_sensor';pubs['/robot/lidar/points'].publish(cloud)
    o=Odometry();o.header.stamp=now;o.header.frame_id='map';o.child_frame_id='gimbal_navigation_base';o.pose.pose.orientation.w=1.;o.pose.pose.position.x=.01*(time.monotonic()-start)
    for t in ['/sensors/mid360/aft_mapped_to_init','/robot/odometry']:pubs[t].publish(o)
    command=Twist();command.linear.x=-.2;command.linear.y=.1;pubs['/red_standard_robot1/cmd_vel'].publish(command)
    pubs['/neupan_status'].publish(String(data=json.dumps({'mode':'driving','navigation_reference':'gimbal','pose':[o.pose.pose.position.x,0.,0.],'motion_block_reason':None})))
    pubs['/robot/sensors/status'].publish(String(data='{"ready":true,"reference_mode":"gimbal"}'))
    if time.monotonic()-start>4.:
     if late is None:late=node.create_publisher(String,'/recording_fixture/late',10)
     late.publish(String(data='late topic captured'))
    rclpy.spin_once(node,timeout_sec=.005)
    if time.monotonic()-start>7.:
     control_publishers={p.node_name for p in node.get_publishers_info_by_topic('/red_standard_robot1/cmd_vel')}
    if child.poll() is not None:raise RuntimeError('recorder exited before Ctrl+C')
   os.killpg(child.pid,signal.SIGINT);child.wait(timeout=40)
   if child.returncode:raise RuntimeError('recorder did not exit cleanly')
   summary=json.loads((folder/'summary.json').read_text());counts=summary['recorded_message_counts']
   required=['/sensors/mid360/livox/lidar','/sensors/mid360/livox/lidar/pointcloud','/sensors/mid360/livox/imu','/robot/odometry','/robot/lidar/points','/red_standard_robot1/cmd_vel','/tf_static','/recording_fixture/late','/sensors/mid360/input_health']
   if any(counts.get(t,0)<1 for t in required):raise RuntimeError('required full-rate or late topic missing: '+str(counts))
   if summary['recording_error'] or not summary['bag_closed']:raise RuntimeError('bag finalization failed')
   if control_publishers!={'verify_robot_recording_fixture'}:raise RuntimeError('recording introduced a control publisher: '+str(control_publishers))
   from rclpy.serialization import deserialize_message
   from rosidl_runtime_py.utilities import get_message
   checks={}
   for db in (folder/'bag').glob('*.db3'):
    with sqlite3.connect(db) as conn:
     for topic,typename,data in conn.execute('SELECT t.name,t.type,m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN (?,?) GROUP BY t.name',('/sensors/mid360/livox/lidar','/sensors/mid360/livox/lidar/pointcloud')):
      msg=deserialize_message(bytes(data),get_message(typename))
      if typename.endswith('/CustomMsg'):assert msg.point_num==2 and msg.points[0].x==1.25 and msg.timebase==123456789
      else:assert msg.width==2 and len(msg.data)==24
      checks[topic]=True
   assert len(checks)==2
   # The diagnostics node has no publishers on velocity/control topics.
   report.update(passed=True,ctrl_c_flush_passed=True,latched_tf_captured=True,latched_native_input_fault_captured=True,late_topic_captured=True,raw_custommsg_and_cloud_deserialized=True,no_recorder_control_publishers=True,recorded_message_counts=counts,recording_directory=str(folder),snapshot_present=(folder/'snapshot/start/config/mid360_gimbal_calibrated.urdf').exists())
   if not report['snapshot_present']:raise RuntimeError('configuration snapshot missing')
   duplicate=subprocess.run([str(ROOT/'record_robot.sh'),'--out',str(folder),'--seconds','1'],capture_output=True,text=True)
   if duplicate.returncode==0:raise RuntimeError('existing capture was overwritten')
   report['overwrite_refused']=True
  except Exception as error:report.update(passed=False,error=str(error))
  finally:
   if child.poll() is None:os.killpg(child.pid,signal.SIGINT);child.wait(timeout=40)
 node.destroy_node();rclpy.shutdown();(OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
