from pathlib import Path
import sys,json
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from scipy.cluster.hierarchy import fclusterdata
root=Path(__file__).resolve().parents[3];sys.path[:0]=[str(root),str(root/'app'),str(root/'src/fzsd_sentry_hardware')]
from lidar_geometry import sensor_to_body,body_self_mask,fixed_mount,mid360_quality_mask
from fzsd_sentry_hardware.geometry import lio_extrinsic,inverse
from scan_pose3d import pose3d_at_time
from real_cloud import TerrainGroundFilter
out=root/'verification/2026-12-09/near_body_residual';prefix=sys.argv[1] if len(sys.argv)>1 else 'before';f=np.load(out/(prefix+'.npz'));raw=f['raw'];nav=f['nav'];tags=f['raw_tags'];imu=f['imu'];odom=f['odom'];rs=f['raw_stamps'];ns=f['nav_stamps'];ro=f['raw_offsets'];no=f['nav_offsets'];mount=fixed_mount(root/'config/mid360_gimbal_calibrated.urdf','gimbal_navigation_base','front_mid360');bi=mount@inverse(lio_extrinsic(root/'config/point_lio_mid360.yaml'))
acc=imu[:,1:4]@bi[:3,:3].T;gyro=np.linalg.norm(imu[:,4:7],axis=1);up=np.median(acc,axis=0);up/=np.linalg.norm(up)
print('IMU body up',up,'gyro norm q',np.quantile(gyro,[.01,.5,.95,1]),'accnorm',np.quantile(np.linalg.norm(acc,axis=1),[.01,.5,.99]))
print('odom rpy q',np.quantile(Rotation.from_quat(odom[:,4:8]).as_euler('xyz',degrees=True),[.01,.5,.99],axis=0))
Rlevel=Rotation.align_vectors([[0,0,1]],[up])[0].as_matrix();bodyall=sensor_to_body(raw,mount);gravity=bodyall@Rlevel.T
rng=np.random.default_rng(42);r=np.linalg.norm(gravity[:,:2],axis=1);candidates=gravity[(r>.6)&(r<4)&(np.abs(gravity[:,2])<.25)][::20];d=np.c_[candidates[:,:2],np.ones(len(candidates))];best=np.zeros(len(candidates),bool)
for _ in range(500):
 ids=rng.choice(len(d),3,replace=False)
 if abs(np.linalg.det(d[ids]))<1e-7:continue
 fit=np.linalg.solve(d[ids],candidates[ids,2])
 if np.linalg.norm(fit[:2])>.10 or abs(fit[2])>.2:continue
 m=np.abs(d@fit-candidates[:,2])<.015
 if m.sum()>best.sum():best=m;plane=fit
for _ in range(3):
 plane=np.linalg.lstsq(d[best],candidates[best,2],rcond=None)[0];best=np.abs(d@plane-candidates[:,2])<.015
print('independent gravity-floor',plane,'support',best.sum(),'/',len(best),'extent',np.ptp(candidates[best,:2],axis=0))
g=TerrainGroundFilter();selected=[];errors=[];nr={int(s):i for i,s in enumerate(ns)};fitvalid=[]
for i,stamp in enumerate(rs):
 if int(stamp) not in nr:continue
 rawp=raw[ro[i]:ro[i+1]].astype(float);b=bodyall[ro[i]:ro[i+1]];t=tags[ro[i]:ro[i+1]];good=np.isfinite(rawp).all(axis=1)&(np.linalg.norm(rawp,axis=1)>=.1);good = good & mid360_quality_mask(rawp,t[:,0].astype('u1')) if prefix!='before' else good;inside=body_self_mask(b,[-.3,-.3,-.02,.3,.3,.554],0);keep=good&~inside;b=b[keep];rawp=rawp[keep];t=t[keep]
 j=nr[int(stamp)];n=nav[no[j]:no[j+1]].astype(float)
 if len(b)!=len(n):continue
 pose=pose3d_at_time(odom.tolist(),float(stamp)*1e-9)
 if pose is None:continue
 rotation=Rotation.from_quat(pose[1]).as_matrix();yaw=np.arctan2(rotation[1,0],rotation[0,0]);Q=Rotation.from_euler('z',-yaw).as_matrix()@rotation
 expected=b@Q.T-[0,0,.506];errors.append(np.max(np.linalg.norm(expected-n,axis=1)))
 hpts=n+[0,0,.506];classified,ground,st=g.process(hpts,float(stamp)*1e-9,(*pose[0][:2],yaw),pose[0][2]);fitvalid.append(st['valid']);h=classified[:,2]
 grav=b@Rlevel.T;actual_h=grav[:,2]-(grav[:,:2]@plane[:2]+plane[2]);near=np.max(np.abs(b[:,:2]),axis=1)<.8;collision=near&(h>=.1)&(h<=.7)
 if collision.any():selected.append(np.c_[b[collision],h[collision],t[collision],np.linalg.norm(rawp[collision],axis=1),actual_h[collision],hpts[collision,2],np.full(collision.sum(),float(stamp)*1e-9)])
a=np.vstack(selected) if selected else np.empty((0,10));print('transform maxerror',np.quantile(errors,[.5,.95,1]),'valid ground frames',sum(fitvalid),'/',len(fitvalid));print('near collisions',len(a));print('columns bodyxyz,terrain_h,tag,intensity,range,independent_ground_h,leveled_z,time')
if len(a):
 print('quantiles',np.quantile(a[:,:9],[0,.01,.1,.5,.9,.99,1],axis=0));print('tags',np.unique(a[:,4],return_counts=True));print('below independently fitted floor 3cm',np.mean(np.abs(a[:,7])<.03));print('outside upper z',np.mean(a[:,2]>.554))
 cells=np.floor(a[:,:3]/.05).astype(int);unique,inv,cnt=np.unique(cells,axis=0,return_inverse=True,return_counts=True);order=np.argsort(cnt)[-15:][::-1];print('top near clusters:');
 for ix in order:
  v=a[inv==ix];print(cnt[ix],np.median(v[:,:9],axis=0).round(4).tolist())
 np.savez_compressed(out/('traced_'+prefix+'_collisions.npz'),points=a,independent_floor=plane,imu_up=up)
