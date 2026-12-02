#!/usr/bin/env python3
"""Read-only raw cloud / chassis odometry / TF observer and offline height audit.
No publishers, controls, process changes, UI access, or controller map inputs.
"""
import argparse,json,math,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation,Slerp
from shapely.vectorized import contains
HERE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(HERE))
from test_sim_arena import obstacles,WORLD
from mapping_evidence import endpoint_evidence

def stamp(m):return m.sec+m.nanosec*1e-9

def percentiles(a):
 a=np.asarray(a);a=a[np.isfinite(a)]
 return {str(p):float(v) for p,v in zip([0,.5,1,5,25,50,75,95,99,99.5,100],np.percentile(a,[0,.5,1,5,25,50,75,95,99,99.5,100]))} if len(a) else {}

def mode(a):
 a=np.asarray(a);a=a[np.isfinite(a)]
 if not len(a):return None
 lo,hi=np.percentile(a,[.5,99.5]);bins=np.arange(math.floor(lo/.002)*.002,hi+.004,.002)
 h,e=np.histogram(a,bins);i=int(h.argmax());return float((e[i]+e[i+1])/2)

def supported_height_candidate(points,hint=.506):
 """Offline candidate only: trusted mounting prior plus broad plane support."""
 a=np.asarray(points);a=a[np.isfinite(a).all(1)]
 rr=np.linalg.norm(a[:,:2],axis=1)
 a=a[(rr>.7)&(rr<2.5)&(a[:,2]<-.15)&(a[:,2]>-2)]
 edges=np.arange(-2,-.149,.01);count,edge=np.histogram(a[:,2],edges)
 centres=(edge[1:]+edge[:-1])/2;count[abs(-centres-hint)>.03]=0
 if count.max()<1:
  return {'accepted':False,'reason':'no histogram support within trusted height window'}
 peak=centres[count.argmax()];cluster=a[abs(a[:,2]-peak)<.02]
 estimate=-float(np.median(cluster[:,2]))
 sectors=np.floor((np.arctan2(cluster[:,1],cluster[:,0])+np.pi)/(2*np.pi)*24).astype(int)
 sector_count=len(np.unique(sectors));span=np.ptp(cluster[:,:2],axis=0)
 design=np.column_stack([cluster[:,:2],np.ones(len(cluster))])
 coefficients=np.linalg.lstsq(design,cluster[:,2],rcond=None)[0]
 slope=float(np.linalg.norm(coefficients[:2]))
 residual99=float(np.percentile(abs(cluster[:,2]-design@coefficients),99))
 accepted=(len(cluster)>=200 and sector_count>=12 and min(span)>=1.5
           and slope<np.tan(np.deg2rad(5)) and residual99<.025
           and abs(estimate-hint)<=.03)
 return {'accepted':bool(accepted),'estimate':estimate,'n':len(cluster),
         'sectors_of_24':sector_count,'xy_span':span.tolist(),
         'plane_slope':slope,'absolute_residual_p99':residual99}

def stress_replay(raw):
 """Synthetic diagnostic cases derived from one captured floor cluster.

 These check estimator rejection, not physical robot motion or hidden terrain.
 """
 p=raw[0];p=p[np.isfinite(p).all(1)];rr=np.linalg.norm(p[:,:2],axis=1)
 base=p[(rr>.7)&(rr<2.5)&(abs(p[:,2]+.505)<.02)]
 cases=[]
 def add(name,points,expected):
  result=supported_height_candidate(points)
  cases.append({'name':name,'expected_accepted':expected,'result':result,
                'passed':result['accepted']==expected})
 for i,frame in enumerate(raw):add(f'real_capture_{i:02d}',frame,True)
 for lift in [.04,.06,.10,.12,.30]:
  platform=base+np.array([0,0,lift])
  add(f'floor_hidden_platform_raised_{lift:.2f}m',platform,False)
  add(f'floor_visible_with_4x_platform_{lift:.2f}m',
      np.concatenate([base,platform,platform,platform,platform]),True)
 sectors=np.floor((np.arctan2(base[:,1],base[:,0])+np.pi)/(2*np.pi)*24).astype(int)
 for n in [3,6,9,12,18,24]:add(f'only_{n}_sectors',base[sectors<n],n>=12)
 for n in [30,100,199,200,500]:
  add(f'only_{n}_points',base[np.linspace(0,len(base)-1,n).astype(int)],n>=200)
 return {'scope':'offline candidate diagnostics; no production estimator change',
         'hint':.506,'hint_tolerance':.03,'min_points':200,'min_sectors_of_24':12,
         'min_xy_span_each_axis':1.5,'max_plane_angle_degrees':5,
         'max_absolute_residual_p99':.025,'cases':cases,
         'passed':all(case['passed'] for case in cases)}

class Observer(Node):
 def __init__(self):
  super().__init__('neupan_readonly_lidar_height_audit')
  self.clouds=[];self.odoms=[];self.statuses=[];self.tfs={};self.last=-1e9
  q=QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT)
  self.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',self.cloud,q)
  self.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',self.odom,50)
  self.create_subscription(String,'/neupan_status',lambda m:self.statuses.append(json.loads(m.data)),10)
  for topic in ['/tf','/red_standard_robot1/tf']:
   self.create_subscription(TFMessage,topic,self.tf,50)
  qs=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  for topic in ['/tf_static','/red_standard_robot1/tf_static']:
   self.create_subscription(TFMessage,topic,self.tf,qs)
 def tf(self,m):
  for t in m.transforms:
   self.tfs[t.child_frame_id]={'parent':t.header.frame_id,'xyz':[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z], 'xyzw':[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]}
 def odom(self,m):
  p,q=m.pose.pose.position,m.pose.pose.orientation
  self.odoms.append([stamp(m.header.stamp),p.x,p.y,p.z,q.x,q.y,q.z,q.w])
 def cloud(self,m):
  t=stamp(m.header.stamp)
  if t-self.last<.3 or len(self.clouds)>=40:return
  self.last=t
  offsets={f.name:f.offset for f in m.fields}; order='>' if m.is_bigendian else '<'
  dt=np.dtype({'names':['x','y','z'],'formats':[order+'f4']*3,'offsets':[offsets[n] for n in ['x','y','z']],'itemsize':m.point_step})
  v=np.ndarray((m.height,m.width),dtype=dt,buffer=bytes(m.data),strides=(m.row_step,m.point_step))
  xyz=np.stack([v[n] for n in ['x','y','z']],axis=-1).reshape(-1,3).copy()
  self.clouds.append((t,xyz,{'stamp':t,'frame':m.header.frame_id,'height':m.height,'width':m.width,'fields':[{'name':f.name,'offset':f.offset,'datatype':f.datatype,'count':f.count} for f in m.fields]}))

def analyse(out):
 z=np.load(out.with_suffix('.npz'));raw=z['raw'];times=z['times'];od=z['odom']
 meta=json.loads(out.with_suffix('.capture.json').read_text())
 # TF verifies chassis -> front_mid360 link translation .400; sensor SDF
 # adds .030 m beyond the advertised link frame, cloud coordinates remain sensor-local.
 ids=np.argsort(od[:,0]);od=od[ids];_,ix=np.unique(od[:,0],return_index=True);od=od[ix]
 valid=(times>=od[0,0])&(times<=od[-1,0]); times=times[valid];raw=raw[valid]
 xyzbody=np.array([np.interp(times,od[:,0],od[:,i]) for i in range(1,4)]).T
 rots=Slerp(od[:,0],Rotation.from_quat(od[:,4:8]))(times)
 shape=obstacles(WORLD).buffer(.15)
 allrows=[];summaries=[];pitches=[]
 for k,(t,pts,pos,rot) in enumerate(zip(times,raw,xyzbody,rots)):
  fin=np.isfinite(pts).all(1);p=pts[fin];idx=np.nonzero(fin)[0]
  sensor=pos+rot.apply([0,0,.43]);world=rot.apply(p)+sensor
  rr=np.linalg.norm(p[:,:2],axis=1);theta=np.arctan2(p[:,2],rr)
  # Index layout: message height=32, width=400 -> ring index=row.
  ring=(idx//400).astype(int)
  openxy=(abs(world[:,0])<19.7)&(abs(world[:,1])<14.7)&~contains(shape,world[:,0],world[:,1])
  floor=openxy&(rr>.7)&(rr<12)&(p[:,2]<-.25)&(p[:,2]>-.9)
  # Open XY 15cm from any SDF solid removes bar/box tops and vertical sides.
  rows=np.column_stack([p[floor],rr[floor],ring[floor],world[floor,2],theta[floor],np.full(floor.sum(),k)])
  allrows.append(rows)
  summaries.append({'stamp':t,'chassis_xyz':pos.tolist(),'sensor_world_xyz':sensor.tolist(),'rpy':rot.as_euler('xyz').tolist(),'all_raw_z':percentiles(p[:,2]),'open_ground_raw_z':percentiles(p[floor,2]),'open_ground_mode_z':mode(p[floor,2]),'open_ground_sensor_correct_world_z':percentiles(world[floor,2]),'ground_n':int(floor.sum())})
 points=np.concatenate(allrows);h=float(meta['statuses'][-1].get('lidar_height',0))
 report={'scope':__doc__,'frames':len(times),'cloud_metadata':meta['cloud_metadata'][0], 'tf':meta['tf'],'status_height':h,'capture_status_first':meta['statuses'][0],'capture_status_last':meta['statuses'][-1],'ground_definition':'actual XY endpoints inside arena and >.15m from all SDF obstacle solids; raw_z -.9..-.25; XY range .7..12m','sensor_local_offset_from_chassis':.43,'advertised_frame_link_offset_from_chassis':.4,'physical_sensor_world_z':percentiles([s['sensor_world_xyz'][2] for s in summaries]),'chassis_world_z':percentiles(xyzbody[:,2]),'all_open_ground_raw_z':percentiles(points[:,2]),'all_open_ground_mode_z':mode(points[:,2]),'all_open_ground_calibrated_z':percentiles(points[:,2]+h),'ground_sensor_correct_world_z':percentiles(points[:,5]),'range_bins':[],'rings':[],'frames_summary':summaries}
 for lo,hi in [(0,1.3),(1.3,2),(2,3),(3,5),(5,8),(8,12)]:
  mask=(points[:,3]>=lo)&(points[:,3]<hi);a=points[mask]
  report['range_bins'].append({'lo':lo,'hi':hi,'n':len(a),'raw_z':percentiles(a[:,2]),'mode_z':mode(a[:,2]),'world_z':percentiles(a[:,5])})
 for ring in range(32):
  a=points[points[:,4]==ring]
  finite=np.isfinite(raw).all(2);rr=np.linalg.norm(raw[:,:,:2],axis=2);ang=np.arctan2(raw[:,:,2],rr)
  aa=ang[:,ring*400:(ring+1)*400]; ff=finite[:,ring*400:(ring+1)*400];aa=aa[ff&np.isfinite(aa)]
  report['rings'].append({'ring':ring,'observed_angle_median':float(np.median(aa)) if len(aa) else None,'configured_angle':float(-.45+ring*(.90757121104+.45)/31),'n_ground':len(a),'ground_raw_z':percentiles(a[:,2]),'mode_z':mode(a[:,2]),'world_z':percentiles(a[:,5])})
 # Independent replay of a candidate calibrator uses no SDF/PGM/odom input.
 candidates=[];guarded=[];actual_geometry=obstacles(WORLD);solid_core=actual_geometry.buffer(-.10)
 for k,(p,pos,rot) in enumerate(zip(raw,xyzbody,rots)):
  p=p[np.isfinite(p).all(1)];rr=np.linalg.norm(p[:,:2],axis=1)
  local=p[(rr>.7)&(rr<2.5)&(p[:,2]<-.15)&(p[:,2]>-2)]
  count,edge=np.histogram(local[:,2],np.arange(-2,-.149,.01));peak=(edge[count.argmax()]+edge[count.argmax()+1])/2
  cluster=local[abs(local[:,2]-peak)<.02];estimate=-float(np.median(cluster[:,2]))
  sectors=np.unique(np.floor((np.arctan2(cluster[:,1],cluster[:,0])+np.pi)/(2*np.pi)*24).astype(int))
  # Horizontal least-squares plane on cluster; not part of production control.
  coefficients=np.linalg.lstsq(np.column_stack([cluster[:,:2],np.ones(len(cluster))]),cluster[:,2],rcond=None)[0]
  candidates.append({'frame':k,'height':estimate,'n':len(cluster),'sectors_of_24':len(sectors),'xy_span':np.ptp(cluster[:,:2],axis=0).tolist(),'plane_coefficients_z_ax_by_c':coefficients.tolist(),'residual_z':percentiles(cluster[:,2]-np.column_stack([cluster[:,:2],np.ones(len(cluster))])@coefficients)})
  for name,height in [('existing',h),('candidate',estimate),('configured_nominal',.506)]:
   ev=endpoint_evidence(p+np.array([0,0,height]));free=ev[ev[:,3]==0];worldfree=rot.apply(free[:,:3])+pos
   # XY only and almost level posture; offsets are vertical and do not affect XY.
   guarded.append({'frame':k,'calibration':name,'height':height,'free_xy_voxels':len(free),'free_endpoints_inside_sdf':int(contains(actual_geometry,worldfree[:,0],worldfree[:,1]).sum()),'free_endpoints_inside_sdf_eroded_10cm':int(contains(solid_core,worldfree[:,0],worldfree[:,1]).sum())})
 report['candidate_no_gt_cluster_replay']={'method':'XY range .7..2.5m; z -2..-.15m; 1cm histogram densest bin; median of cluster within +/-.02m; horizontal plane/24 sector diagnostics measured, not applied as an algorithm change','heights':percentiles([c['height'] for c in candidates]),'support':percentiles([c['n'] for c in candidates]),'sector_support':percentiles([c['sectors_of_24'] for c in candidates]),'frames':candidates,'limitations':'This replay sees genuine floor at all 24 sectors; it does not prove rejection of an elevated platform that hides all lower floor. A production estimator must require trusted mounting/height bounds and reject insufficient floor support.'}
 report['guarded_mapping_endpoint_replay']=guarded
 report['trusted_height_hint_stress_replay']=stress_replay(raw)
 report['open_ground_count']=len(points)
 report['open_ground_false_occupied_fraction_existing_height']=float(np.mean(points[:,2]+h>=.1))
 report['open_ground_underground_fraction_existing_height']=float(np.mean(points[:,2]+h<-.03))
 report['configured_nominal_ground_metrics']={
  'height':.506,'ground_z':percentiles(points[:,2]+.506),
  'false_occupied_count':int(np.count_nonzero(points[:,2]+.506>=.1)),
  'rejected_below_ground_min_fraction':float(np.mean(points[:,2]+.506<-.03))}
 out.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
 np.savez_compressed(str(out)+'.ground.npz',points=points,columns=['raw_x','raw_y','raw_z','range_xy','ring','correct_world_z','elevation','frame'])
 print(json.dumps({k:v for k,v in report.items() if k not in ['tf','capture_status_first','capture_status_last','frames_summary','rings']},indent=2),flush=True)
 print('RINGS',json.dumps(report['rings']),flush=True)
 return report

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=float,default=22);p.add_argument('--offline',action='store_true');p.add_argument('--output',type=Path,default=Path(__file__).with_suffix(''));a=p.parse_args();out=a.output
 if not a.offline:
  rclpy.init();n=Observer();end=time.monotonic()+a.seconds
  while time.monotonic()<end and len(n.clouds)<40:rclpy.spin_once(n,timeout_sec=.03)
  # Complete stamp bracketing via a few ordinary read-only subscription spins.
  end=time.monotonic()+.3
  while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
  n.destroy_node();rclpy.shutdown()
  if not n.clouds or not n.odoms or not n.statuses:raise RuntimeError('raw/odom/status missing')
  out.parent.mkdir(parents=True,exist_ok=True)
  np.savez_compressed(out.with_suffix('.npz'),raw=np.stack([x[1] for x in n.clouds]),times=[x[0] for x in n.clouds],odom=n.odoms)
  out.with_suffix('.capture.json').write_text(json.dumps({'tf':n.tfs,'cloud_metadata':[x[2] for x in n.clouds],'statuses':n.statuses},indent=2)+'\n')
 analyse(out)
if __name__=='__main__':main()
