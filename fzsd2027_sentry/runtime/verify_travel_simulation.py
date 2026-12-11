#!/usr/bin/env python3
"""Measured live Gazebo navigation tests, isolated from any physical robot."""
import argparse,json,math,os,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String,Empty
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry,Path as NavPath
from sensor_msgs.msg import PointCloud2
from processes import living
from fzsd_sentry_hardware.geometry import decode_xyz
ROOT=Path(__file__).resolve().parents[1];NS='red_standard_robot1'

def quat_yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def quantile(a):return None if not len(a) else dict(zip(['p50','p95','max'],map(float,np.percentile(a,[50,95,100]))))
def gap(pose,obj):
 x,y,theta=pose;dx,dy=np.asarray(obj['position'][:2])-[x,y];hx,hy=np.asarray(obj['size'][:2])/2;c,s=math.cos(theta),math.sin(theta)
 return max(abs(dx)-(.3*abs(c)+.25*abs(s))-hx,abs(dy)-(.3*abs(s)+.25*abs(c))-hy,
            abs(dx*c+dy*s)-.3-(hx*abs(c)+hy*abs(s)),abs(-dx*s+dy*c)-.25-(hx*abs(s)+hy*abs(c)))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
 p.add_argument('--scenario',choices=['general','straight','corridor','unknown'],default='general');p.add_argument('--gap',type=float,default=.8);p.add_argument('--expect-bypass',action='store_true')
 a=p.parse_args();out=a.out.resolve();out.mkdir(parents=True,exist_ok=True)
 if os.environ.get('ROS_DOMAIN_ID')!='42' or os.environ.get('IGN_PARTITION')!='fzsd2027_travel_20261211':raise RuntimeError('requires owned simulation domain42 and travel partition')
 if not any('perception_test_world.sdf' in r['command'] for r in living('sim')):raise RuntimeError('Owned perception_test world required')
 objects=json.loads((ROOT/'config/perception_test_objects.json').read_text());map_objects=list(objects)
 added=[]
 if a.scenario=='corridor':
  for side in [-1,1]:added.append({'name':'passage_'+str(side),'position':[2.7+side*(a.gap/2+.05),0.,.6],'size':[.1,3.2,1.2],'classification':'obstacle'})
 elif a.scenario=='unknown':added.append({'name':'unmapped_low_box','position':[2.5,0.,.09],'size':[.45,.5,.18],'classification':'obstacle'})
 for obj in added:
  x,y,z=obj['position'];sx,sy,sz=obj['size'];name=obj['name']
  sdf=f'<sdf version="1.7"><model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="box"><collision name="box"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision><visual name="box"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual></link></model></sdf>'
  result=subprocess.run(['ign','service','-s','/world/default/create','--reqtype','ignition.msgs.EntityFactory','--reptype','ignition.msgs.Boolean','--timeout','3000','--req','sdf: '+json.dumps(sdf)],capture_output=True,text=True,timeout=6)
  if result.returncode or 'true' not in result.stdout.lower():raise RuntimeError('fixture insertion failed: '+result.stdout+result.stderr)
 objects+=added
 if a.scenario!='unknown':map_objects+=added
 (out/'objects.json').write_text(json.dumps(objects,indent=2)+'\n');(out/'map_objects.json').write_text(json.dumps(map_objects,indent=2)+'\n')
 subprocess.run(['python3',str(ROOT/'runtime/generate_perception_map.py'),'--objects',str(out/'map_objects.json'),'--out',str(out/'fixture')],check=True,capture_output=True)
 rclpy.init();n=rclpy.create_node('verify_live_travel_simulation');latest={};poses=[];statuses=[];frames=[];errors=[];paths=[];scene_hit_count=0
 def body(m):
  t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if poses and t-poses[-1][0]<.009:return
  v=m.twist.twist.linear;w=m.twist.twist.angular
  poses.append([t,m.pose.pose.position.x,m.pose.pose.position.y,quat_yaw(m.pose.pose.orientation),math.hypot(v.x,v.y),w.z])
 def status(m):s=json.loads(m.data);latest['status']=s;statuses.append((time.monotonic(),s))
 def diagnostic(m):d=json.loads(m.data);latest['frame']=d;frames.append((time.monotonic(),d))
 def route(m):paths.append({'t':time.monotonic(),'xy':[[p.pose.position.x,p.pose.position.y] for p in m.poses]})
 def scene(m):
  nonlocal scene_hit_count
  cloud=decode_xyz(m)
  if cloud is None or not len(cloud):return
  cloud=cloud[::max(1,len(cloud)//350)]
  residual=[]
  for obj in objects:
   d=np.abs(cloud-np.asarray(obj['position']))-np.asarray(obj['size'])/2
   residual.append(np.abs(np.linalg.norm(np.maximum(d,0),axis=1)+np.minimum(np.max(d,axis=1),0)))
  errors.extend(np.min(residual,axis=0).tolist())
  if a.scenario=='unknown':
   obj=added[0];hits=np.all(abs(cloud-np.asarray(obj['position']))<np.asarray(obj['size'])/2+.03,axis=1);scene_hit_count+=int(hits.sum())
 n.create_subscription(Odometry,'/'+NS+'/chassis_odometry_gt',body,10)
 n.create_subscription(String,'/neupan_status',status,10)
 n.create_subscription(String,'/simulation/frame_diagnostics',diagnostic,10)
 n.create_subscription(NavPath,'/neupan_global_path',route,10)
 n.create_subscription(PointCloud2,'/neupan_scene_cloud',scene,qos_profile_sensor_data)
 goal=n.create_publisher(PoseStamped,'/goal_pose',10);maps=n.create_publisher(String,'/neupan_set_map',10);cancel=n.create_publisher(Empty,'/neupan_cancel',10)
 def spin(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
 report={'passed':False,'actual_gazebo':True,'physical_hardware_tested':False,'scenario':a.scenario,'passage_gap':a.gap if a.scenario=='corridor' else None,'legs':[]}
 try:
  end=time.monotonic()+35
  while not poses or not latest.get('status',{}).get('points') or not latest.get('frame'):
   spin(.1)
   if time.monotonic()>end:raise RuntimeError('navigation sources not ready')
  report['travel_heading_enabled']=latest['frame'].get('travel_heading_enabled',False)
  report['speed_limit']=latest['status'].get('max_linear');report['source']='Gazebo ground truth, not native LIO'
  cancel.publish(Empty());spin(.3)
  end=time.monotonic()+10
  while latest.get('status',{}).get('global_map')!=str(out/'fixture.yaml'):
   maps.publish(String(data=str(out/'fixture.yaml')));spin(.2)
   if time.monotonic()>end:raise RuntimeError('map not acknowledged')
  spin(1.5)
  targets=([(-1.6,2.2),(2.8,2.5),(-1.6,2.2)] if a.scenario=='general' else [(3.3,2.2),(2.5,-2.6)] if a.scenario=='straight' else [(2.7,2.6),(2.7,-2.6)] if a.scenario=='corridor' else [(2.5,2.8)])
  active_start=len(poses)
  for gx,gy in targets:
   first=len(poses);sfirst=len(statuses);ffirst=len(frames);begin=time.monotonic();m=PoseStamped();m.header.frame_id='map';m.pose.position.x=gx;m.pose.position.y=gy;m.pose.orientation.w=1.;goal.publish(m)
   response=None;moving=None;recognized=False;status_goal=None
   while time.monotonic()-begin<70:
    spin(.05);s=latest['status'];match=s.get('goal') and np.linalg.norm(np.array(s['goal'][:2])-[gx,gy])<.01
    if match:
     recognized=True
     if response is None:response=time.monotonic()-begin
     if moving is None and math.hypot(*s.get('cmd',[0,0]))>.1:moving=time.monotonic()-begin
     if s.get('mode') in ['arrived','failed']:status_goal=s;break
    if poses and min(gap(poses[-1][1:4],o) for o in objects if o['classification']=='obstacle')<.005:
     cancel.publish(Empty());raise RuntimeError('independent physical-footprint clearance exhausted')
   elapsed=time.monotonic()-begin
   sample=np.asarray(poses[first:]);current=[v for t,v in statuses[sfirst:] if v.get('goal') and np.linalg.norm(np.array(v['goal'][:2])-[gx,gy])<.01]
   f=[v for t,v in frames[ffirst:]];s=latest['status']
   result={'goal':[gx,gy],'elapsed_seconds':elapsed,'mode':s.get('mode'),'ack_seconds':response,'first_motion_seconds':moving,'goal_plan_ms':s.get('goal_plan_ms'),'arrival_measured_speed':s.get('measured_speed'),'goal_distance':float(np.linalg.norm(sample[-1,1:3]-[gx,gy])),'path_length':float(np.linalg.norm(np.diff(sample[:,1:3],axis=0),axis=1).sum()),'speed_mps':quantile(sample[:,4]),'joint_error_deg':quantile([abs(v['joint_yaw'])*180/math.pi for v in f]),'stale_stop_frames':sum(v.get('motion_block_reason')=='pointcloud_stale' for v in current),'pointcloud_source_age':quantile([v['pointcloud_source_age'] for v in current if v.get('pointcloud_source_age') is not None])}
   report['legs'].append(result);print(json.dumps(result),flush=True)
   if not recognized or s.get('mode')!='arrived':raise RuntimeError('goal did not arrive')
   if result['arrival_measured_speed']>.20:raise RuntimeError('arrival declared while still moving too fast')
   spin(1.)
  # Explicit cancel during a further motion; no yaw motion may remain commanded.
  m=PoseStamped();m.header.frame_id='map';m.pose.position.x=2.7;m.pose.position.y=0.;m.pose.orientation.w=1.;goal.publish(m);spin(.8)
  cancel.publish(Empty());spin(1.)
  report['cancel_stop_speed']=float(poses[-1][4]);report['cancel_stop_angular_rate']=float(abs(poses[-1][5]));report['cancel_status']=latest['status'].get('mode')
  if report['cancel_stop_speed']>.08 or report['cancel_stop_angular_rate']>.15:raise RuntimeError('cancel did not settle chassis motion')
  arr=np.asarray(poses[active_start:]);minimum=min(gap(row[1:4],obj) for row in arr for obj in objects if obj['classification']=='obstacle')
  report['independent_footprint']={'actual_size':[.6,.5],'minimum_separating_axis_gap':minimum,'overlap_samples':sum(any(gap(row[1:4],obj)<=0 for obj in objects if obj['classification']=='obstacle') for row in arr)}
  if minimum<=0:raise RuntimeError('physical body overlapped an obstacle')
  # Independent chassis GT displacement, not commanded direction, establishes
  # that the head really follows motion. Ignore low-speed vector noise.
  t=arr[:,0];k=np.searchsorted(t,t-.2,side='right')-1;j=np.flatnonzero(k>=0);k=k[j]
  velocity=(arr[j,1:3]-arr[k,1:3])/(t[j]-t[k])[:,None]
  moving=np.linalg.norm(velocity,axis=1)>.35
  middle_yaw=arr[j,3]+np.arctan2(np.sin(arr[k,3]-arr[j,3]),np.cos(arr[k,3]-arr[j,3]))/2
  error=np.arctan2(velocity[:,1],velocity[:,0])-middle_yaw
  heading_error=np.abs(np.degrees(np.arctan2(np.sin(error),np.cos(error))))[moving]
  report['body_to_actual_motion_error_deg']=quantile(heading_error)
  if report['travel_heading_enabled'] and (not len(heading_error) or np.percentile(heading_error,50)>10 or np.percentile(heading_error,95)>45):
   raise RuntimeError('chassis head did not follow actual travel direction')
  report['scene_surface_residual_p95']=float(np.percentile(errors,95));report['unknown_box_scene_hits']=scene_hit_count
  if a.scenario=='unknown' and scene_hit_count==0:raise RuntimeError('unmapped obstacle was never observed in the actual scene cloud')
  if report['scene_surface_residual_p95']>.05:raise RuntimeError('rotating cloud moved away from physical world')
  if any(v['stale_stop_frames'] for v in report['legs']):raise RuntimeError('stale-cloud stop during route')
  if a.scenario=='corridor':
   middle=arr[(abs(arr[:,2])<1.55)]
   report['passed_between_walls']=bool(len(middle) and np.mean(abs(middle[:,1]-2.7)<a.gap/2)>.98)
   if a.expect_bypass:
    report['refused_too_small_passage']=not report['passed_between_walls']
    if report['passed_between_walls']:raise RuntimeError('entered a physically too-small passage')
   elif not report['passed_between_walls']:raise RuntimeError('route bypassed the narrow passage')
  report['passed']=True
 except Exception as e:report['error']=str(e);print('ERROR',e,flush=True)
 finally:
  cancel.publish(Empty());spin(.4)
  np.savez_compressed(out/'samples.npz',chassis=np.asarray(poses),status_time=np.array([t for t,s in statuses]))
  (out/'statuses.jsonl').write_text(''.join(json.dumps(dict(t=t,**s))+'\n' for t,s in statuses))
  (out/'frames.jsonl').write_text(''.join(json.dumps(dict(t=t,**s))+'\n' for t,s in frames))
  (out/'routes.jsonl').write_text(''.join(json.dumps(path)+'\n' for path in paths))
  (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
  n.destroy_node();rclpy.shutdown()
 return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
