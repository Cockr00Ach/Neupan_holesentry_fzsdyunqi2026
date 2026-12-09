#!/usr/bin/env python3
"""Exercise an owned domain-67 Gazebo world; commands never reach a real robot.

Start perception_test using config/sim_gimbal.yaml, --no-bridge and the supplied
verification world.yaml. This test owns only its subprocesses and leaves zeros.
"""
import argparse,json,math,os,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import PointCloud2,Imu
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from rmoss_interfaces.msg import ChassisCmd,GimbalCmd
from scipy.spatial.transform import Rotation
from processes import living,record
from sim_lidar import load_sim_lidar
from lidar_geometry import mounting_transform,body_self_mask
from fzsd_sentry_hardware.geometry import fixed_mount,decode_xyz

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-09/field_simulation'
NS='red_standard_robot1';PREFIX='/simulation/gimbal_reference/'+NS

def angle(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def main():
 global OUT
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--out',type=Path,default=OUT)
 parser.add_argument('--lidar-profile',type=Path,default=ROOT/'config/sim_gimbal.yaml')
 parser.add_argument('--probe-pair',action='store_true',help='insert symmetric 18cm physical boxes to measure the blind side')
 args=parser.parse_args();OUT=args.out.resolve()
 params,_=load_sim_lidar(args.lidar_profile)
 if os.environ.get('ROS_DOMAIN_ID')!='67' or os.environ.get('IGN_PARTITION')!='fzsd2027_gimbal_repair':raise RuntimeError('Only isolated simulation domain/partition allowed')
 if not any('perception_test_world.sdf' in p['command'] for p in living('sim')):raise RuntimeError('Owned perception_test world required')
 OUT.mkdir(parents=True,exist_ok=True)
 rclpy.init();n=rclpy.create_node('verify_gimbal_simulation')
 objects=json.loads((ROOT/'config/perception_test_objects.json').read_text())
 if args.probe_pair:
  for name,side in [('left_probe',1.),('right_probe',-1.)]:
   x,y=2.5-1.2*side*math.sin(.3),-2.6+1.2*side*math.cos(.3)
   obj={'name':name,'position':[x,y,.09],'size':[.3,.3,.18],'classification':'obstacle'}
   objects.append(obj)
   sdf=f'<sdf version="1.7"><model name="{name}"><static>true</static><pose>{x} {y} .09 0 0 0</pose><link name="box"><collision name="box"><geometry><box><size>.3 .3 .18</size></box></geometry></collision><visual name="box"><geometry><box><size>.3 .3 .18</size></box></geometry></visual></link></model></sdf>'
   result=subprocess.run(['ign','service','-s','/world/default/create','--reqtype','ignition.msgs.EntityFactory','--reptype','ignition.msgs.Boolean','--timeout','3000','--req','sdf: '+json.dumps(sdf)],capture_output=True,text=True,timeout=6)
   if result.returncode or 'true' not in result.stdout.lower():raise RuntimeError('physical probe creation failed: '+result.stdout+result.stderr)
 (OUT/'world_objects.json').write_text(json.dumps(objects,indent=2)+'\n')
 subprocess.run(['python3',str(ROOT/'runtime/generate_perception_map.py'),'--objects',str(OUT/'world_objects.json'),'--out',str(OUT/'fixture')],check=True,capture_output=True)
 phase={'name':'startup'};scene_errors={}
 visibility={'frames':0,'left_near_low_returns':0,'right_near_low_returns':0,'startup_left_probe_returns':0,'startup_right_probe_returns':0}

 # All callbacks record actual ROS data, never manufacture vehicle motion.
 poses=[];navs=[];statuses=[];scene_frames=[];startup_clouds=[];imu_angles=[];latest={};report={'passed':False,'actual_gazebo':True,'physical_hardware_tested':False,'pose_source':'Gazebo ground truth through simulation-only reference adapter, not LIO','stages':[],'navigation':[]}
 def body(m):poses.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,angle(m.pose.pose.orientation)])
 def nav(m):navs.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,angle(m.pose.pose.orientation)])
 def status(m):
  s=json.loads(m.data);latest['status']=s;statuses.append((time.monotonic(),dict(s,phase=phase['name'])))
 def scene(m):
  a=decode_xyz(m)
  if a is not None and len(a):scene_frames.append(a[::max(1,len(a)//1000)])
  if a is not None and len(a):
   residuals=[]
   for obj in objects:
    d=np.abs(a-np.asarray(obj['position']))-np.asarray(obj['size'])/2
    sdf=np.linalg.norm(np.maximum(d,0),axis=1)+np.minimum(np.max(d,axis=1),0)
    residuals.append(np.abs(sdf))
   scene_errors.setdefault(phase['name'],[]).append(np.min(residuals,axis=0))
  if len(scene_frames)>80:scene_frames.pop(0)
 mount=mounting_transform(params['sensor_mount_xyz'],params['sensor_mount_rpy'])
 report['lidar_profile']=str(args.lidar_profile);report['sensor_mount_xyz']=params['sensor_mount_xyz']
 report['visibility']=visibility
 def raw_cloud(m):
  if not navs:return
  raw=decode_xyz(m);raw=raw[np.isfinite(raw).all(axis=1)];body=raw@mount[:3,:3].T+mount[:3,3]
  body=body[~body_self_mask(body,params['sensor_self_boxes'],params['sensor_self_margin'],yaw_swept=params.get('sensor_self_yaw_swept',False))]
  near=(np.linalg.norm(body[:,:2],axis=1)<3.)&(body[:,2]>=-.03)&(body[:,2]<.25)
  visibility['frames']+=1
  visibility['left_near_low_returns']+=int(np.count_nonzero(near&(body[:,1]>.4)))
  visibility['right_near_low_returns']+=int(np.count_nonzero(near&(body[:,1]<-.4)))
  if phase['name']=='startup' and args.probe_pair:
   if len(startup_clouds)<20:startup_clouds.append(body.copy())
   _,x,y,g=navs[-1];c,s=math.cos(g),math.sin(g)
   world=body.copy();world[:,:2]=body[:,:2]@np.array([[c,s],[-s,c]])+[x,y]
   for obj in objects[-2:]:
    hit=np.all(abs(world-np.asarray(obj['position']))<np.asarray(obj['size'])/2+.03,axis=1)
    visibility['startup_'+obj['name']+'_returns']+=int(hit.sum())
 n.create_subscription(PointCloud2,'/'+NS+'/livox/lidar',raw_cloud,qos_profile_sensor_data)
 def imu(m):
  if not navs:return
  q=m.orientation;raw=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
  if 'imu_world_alignment' not in latest:
   # Gazebo IMU orientation is relative to its full startup orientation,
   # including mounting roll. Align one fixed 3D zero, not just projected yaw.
   latest['imu_world_alignment']=Rotation.from_euler('z',navs[-1][3]).as_matrix()@mount[:3,:3]@raw.T
  rot=latest['imu_world_alignment']@raw@mount[:3,:3].T
  imu_angles.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,math.atan2(rot[1,0],rot[0,0])])
 n.create_subscription(Odometry,'/'+NS+'/chassis_odometry_gt',body,10)
 n.create_subscription(Odometry,PREFIX+'/odometry',nav,10)
 n.create_subscription(Imu,'/'+NS+'/livox/imu',imu,qos_profile_sensor_data)
 n.create_subscription(String,'/neupan_status',status,10)
 n.create_subscription(PointCloud2,'/neupan_scene_cloud',scene,10)
 commands=n.create_publisher(ChassisCmd,PREFIX+'/chassis_cmd',10)
 gimbals=n.create_publisher(GimbalCmd,'/'+NS+'/robot_base/gimbal_cmd',10)
 goals=n.create_publisher(PoseStamped,'/goal_pose',10)
 maps=n.create_publisher(String,'/neupan_set_map',10)
 children=[];logs=[]
 def launch(name,args):
  log=(OUT/(name+'.log')).open('w');logs.append(log)
  p=subprocess.Popen(args,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  children.append(p);record('sim',p.pid);return p
 def bridge(preview):
  cmd=['python3',str(ROOT/'app/neupan_ros2_bridge.py'),'--ros-args','--params-file',str(ROOT/'config/robot.yaml'),'--params-file',str(ROOT/'run/sim/logs/lidar_params.yaml'),'-p','use_sim_time:=true','-p','odom_topic:='+PREFIX+'/odometry','-p','points_topic:=/'+NS+'/livox/lidar','-p','publish_mapping_observations:=true','-p','publish_tf:=true','-r','/'+NS+'/robot_base/chassis_cmd:='+('/inspection/gimbal/chassis_cmd' if preview else PREFIX+'/chassis_cmd')]
  return launch('bridge_preview' if preview else 'bridge_navigation',cmd)
 def stop_child(p):
  if p.poll() is None:
   p.send_signal(signal.SIGINT)
   try:p.wait(timeout=4)
   except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=4)
 def spin(seconds,v=None,w=0.,gyaw=None):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   if v is not None:
    m=ChassisCmd();m.type=ChassisCmd.VELOCITY;m.twist.linear.x=float(v[0]);m.twist.linear.y=float(v[1]);m.twist.angular.z=float(w);commands.publish(m)
   if gyaw is not None:
    g=GimbalCmd();g.yaw_type=GimbalCmd.ABSOLUTE_ANGLE;g.pitch_type=GimbalCmd.ABSOLUTE_ANGLE;g.position.yaw=float(gyaw);gimbals.publish(g)
   rclpy.spin_once(n,timeout_sec=.01)
 def stage(name,seconds,v,w,gyaw):
  phase['name']=name
  i,j=len(poses),len(navs);start=time.monotonic();t0=navs[-1][0]
  while navs[-1][0]-t0<seconds:
   spin(.05,v,w,gyaw)
   if time.monotonic()-start>max(30.,seconds*4):raise RuntimeError('simulation-time stage timeout')
  a=np.asarray(poses[i:]);b=np.asarray(navs[j:])
  if len(a)<5 or len(b)<5:raise RuntimeError('missing measured poses in '+name)
  stat={'name':name,'wall_seconds':time.monotonic()-start,'chassis_yaw_span':float(np.ptp(np.unwrap(a[:,3]))),'gimbal_yaw_span':float(np.ptp(np.unwrap(b[:,3]))),'center_max_deviation':float(np.max(np.linalg.norm(a[:,1:3]-a[0,1:3],axis=1))),'displacement':(a[-1,1:3]-a[0,1:3]).tolist(),'displacement_in_navigation':(np.array([[math.cos(b[0,3]),math.sin(b[0,3])],[-math.sin(b[0,3]),math.cos(b[0,3])]])@(a[-1,1:3]-a[0,1:3])).tolist()}
  report['stages'].append(stat);print(json.dumps(stat),flush=True);return stat
 try:
  b=bridge(True)
  deadline=time.monotonic()+40
  while len(poses)<10 or len(navs)<10 or 'status' not in latest or not scene_frames:
   spin(.1,[0,0],0.,0.)
   if b.poll() is not None:raise RuntimeError('production bridge exited')
   if time.monotonic()>deadline:raise RuntimeError('actual inputs timed out')
  spin(2.,[0,0],0.,0.)
  # A complete chassis turn while the IMU-controlled gimbal holds world yaw=0.
  st=stage('chassis_turn_gimbal_stabilized',18.,[0,0],.65,0.)
  if st['chassis_yaw_span']<6.2 or st['gimbal_yaw_span']>.35 or st['center_max_deviation']>.12:raise RuntimeError('independent chassis/gimbal rotation failed')
  spin(1.,[0,0],0.,0.)
  # Ramp a complete gimbal turn, rather than step 2pi instantaneously.
  phase['name']='gimbal_turn_chassis_stopped'
  i,j=len(poses),len(navs);t0=navs[-1][0];wall=time.monotonic()
  while navs[-1][0]-t0<14.:
   target=min(2*math.pi,.5*(navs[-1][0]-t0));spin(.05,[0,0],0.,target)
   if time.monotonic()-wall>45:raise RuntimeError('gimbal sweep timeout')
  a=np.asarray(poses[i:]);bposes=np.asarray(navs[j:]);st={'name':'gimbal_turn_chassis_stopped','chassis_yaw_span':float(np.ptp(np.unwrap(a[:,3]))),'gimbal_yaw_span':float(np.ptp(np.unwrap(bposes[:,3]))),'center_max_deviation':float(np.max(np.linalg.norm(a[:,1:3]-a[0,1:3],axis=1)))};report['stages'].append(st);print(json.dumps(st),flush=True)
  if st['gimbal_yaw_span']<6. or st['chassis_yaw_span']>.35 or st['center_max_deviation']>.12:raise RuntimeError('gimbal-only motion failed')
  spin(1.,[0,0],0.,2*math.pi)
  st=stage('forward_translation',2.,[.25,0],0.,2*math.pi)
  if st['displacement_in_navigation'][0]<.2 or abs(st['displacement_in_navigation'][1])>.10:raise RuntimeError('forward velocity frame incorrect')
  spin(.7,[0,0],0.,2*math.pi)
  st=stage('diagonal_translation',1.5,[.2,.15],0.,2*math.pi)
  if min(st['displacement_in_navigation'])<.1:raise RuntimeError('diagonal velocity frame incorrect')
  spin(1.,[0,0],0.,2*math.pi+.9)
  stop_child(b);latest.pop('status',None);b=bridge(False)
  deadline=time.monotonic()+35
  while time.monotonic()<deadline:
   spin(.2,None,gyaw=2*math.pi+.9)
   if latest.get('status',{}).get('mode')=='waiting for goal' and maps.get_subscription_count() and goals.get_subscription_count():break
  else:raise RuntimeError('navigation bridge did not become ready')
  deadline=time.monotonic()+15
  while not latest.get('status',{}).get('global_map'):
   maps.publish(String(data=str(OUT/'fixture.yaml')))
   spin(.5,None,gyaw=2*math.pi+.9)
   if time.monotonic()>deadline:raise RuntimeError('known fixture map was not acknowledged')
  for gx,gy in [(-1.6,2.2),(2.8,2.5)]:
   phase['name']='navigation_'+str(gx)+'_'+str(gy)
   start=len(poses);begin=time.monotonic();m=PoseStamped();m.header.frame_id='map';m.pose.position.x=gx;m.pose.position.y=gy;m.pose.orientation.w=1.;goals.publish(m)
   seen=False;sent=time.monotonic()
   while time.monotonic()-begin<65:
    spin(.1,None,gyaw=2*math.pi+.9);s=latest.get('status',{})
    if s.get('goal') and np.linalg.norm(np.asarray(s['goal'][:2])-[gx,gy])<.01:seen=True
    if not seen and time.monotonic()-sent>1.:goals.publish(m);sent=time.monotonic()
    if seen and s.get('mode') in ('arrived','failed'):break
   s=latest.get('status',{});arr=np.asarray(poses[start:]);distance=float(np.linalg.norm(arr[-1,1:3]-[gx,gy])) if len(arr) else None
   stat={'goal':[gx,gy],'mode':s.get('mode'),'wall_seconds':time.monotonic()-begin,'distance':distance,'path_length':float(np.linalg.norm(np.diff(arr[:,1:3],axis=0),axis=1).sum()) if len(arr)>1 else 0.,'last_status':s};report['navigation'].append(stat);print(json.dumps(stat),flush=True)
   if not seen or s.get('mode')!='arrived':raise RuntimeError('navigation did not arrive')
   spin(1.,None,gyaw=2*math.pi+.9)
  # Independent footprint SAT check against source world geometry; planner
  # status alone cannot certify that the physical body avoided obstacles.
  collision_samples=0;minimum_gap=float('inf')
  trajectory=np.asarray(poses);x,y,theta=trajectory[:,1],trajectory[:,2],trajectory[:,3]
  c,s=np.cos(theta),np.sin(theta)
  for obj in objects:
    if obj['classification']!='obstacle':continue
    center=np.asarray(obj['position'][:2]);half=np.asarray(obj['size'][:2])/2
    dx,dy=center[0]-x,center[1]-y;hx,hy=half
    gaps=np.array([abs(dx)-(.3*abs(c)+.25*abs(s))-hx,
      abs(dy)-(.3*abs(s)+.25*abs(c))-hy,
      abs(dx*c+dy*s)-.3-(hx*abs(c)+hy*abs(s)),
      abs(-dx*s+dy*c)-.25-(hx*abs(s)+hy*abs(c))]).max(axis=0)
    minimum_gap=min(minimum_gap,float(gaps.min()));collision_samples+=int(np.count_nonzero(gaps<=0))
  report['independent_footprint']={'size':[.6,.5],'obstacle_source':str(OUT/'world_objects.json'),'overlap_samples':collision_samples,'minimum_separating_axis_gap':minimum_gap}
  if collision_samples:raise RuntimeError('physical footprint overlapped a fixture obstacle')
  report['scene_world_surface_checks']={}
  for name,rows in scene_errors.items():
   errors=np.concatenate(rows)
   report['scene_world_surface_checks'][name]={'points':len(errors),'p95_m':float(np.percentile(errors,95)),'within_3cm_fraction':float(np.mean(errors<.03))}
  for name in ['chassis_turn_gimbal_stabilized','gimbal_turn_chassis_stopped','forward_translation','diagonal_translation']:
   check=report['scene_world_surface_checks'].get(name,{})
   if check.get('points',0)<100 or check.get('p95_m',1.)>.05:raise RuntimeError('scene moved away from actual static world during '+name)
  imu_data=np.asarray(imu_angles);navigation=np.asarray(navs)
  estimate=np.interp(imu_data[:,0],navigation[:,0],np.unwrap(navigation[:,3]))
  errors=np.abs(np.arctan2(np.sin(imu_data[:,1]-estimate),np.cos(imu_data[:,1]-estimate)))
  report['imu_relative_orientation_check']={'startup_3d_zero_aligned_to_gazebo_truth':True,'p95_error_rad':float(np.percentile(errors,95))}
  if np.percentile(errors,95)>.05:raise RuntimeError('mounted IMU relative orientation disagrees with gimbal truth')
  if args.probe_pair and (visibility['startup_left_probe_returns']<10 or visibility['startup_right_probe_returns']>3):raise RuntimeError('left-mounted low-obstacle blind-side check failed')
  navigation_status=[(t,s) for t,s in statuses if s['phase'].startswith('navigation_')]
  active=[s for t,s in navigation_status if s.get('mode') not in ('arrived','waiting for goal')]
  ages=[s['pointcloud_source_age'] for s in active if s.get('pointcloud_source_age') is not None]
  stale=sum(s.get('motion_block_reason')=='pointcloud_stale' for s in active)
  report['pointcloud_freshness']={'navigation_status_frames':len(active),'stale_stop_status_frames':stale,
      'p95_source_age_seconds':float(np.percentile(ages,95)) if ages else None}
  if stale or (ages and np.percentile(ages,95)>.30):raise RuntimeError('navigation scan processing fell behind or stopped on stale clouds')
  report['passed']=True
 except Exception as error:
  report['error']=str(error);print('ERROR: '+str(error),flush=True)
 finally:
  # Stop owned planner before publishing the final manual zero.
  for p in reversed(children):stop_child(p)
  spin(.3,[0,0],0.)
  for log in logs:log.close()
  report['pose_samples']=len(poses);report['scene_frames']=len(scene_frames)
  (OUT/'status_samples.jsonl').write_text(''.join(json.dumps(dict(t=t,**{k:s.get(k) for k in ['phase','mode','pose','cmd','raw_action','measured_speed','solve_ms','motion_block_reason','pointcloud_source_age','pose_source_age','reference_clearance']}))+'\n' for t,s in statuses))
  np.savez_compressed(OUT/'gazebo_samples.npz',startup_raw_body=np.vstack(startup_clouds) if startup_clouds else np.empty((0,3)),chassis=np.asarray(poses),navigation=np.asarray(navs),lidar_imu=np.asarray(imu_angles),scene=np.vstack(scene_frames) if scene_frames else np.empty((0,3)))
  (OUT/'gazebo_report.json').write_text(json.dumps(report,indent=2)+'\n')
  n.destroy_node();rclpy.shutdown()
 return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
