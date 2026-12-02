#!/usr/bin/env python3
"""Offline map and recorded endpoint audit. No ROS node, controls or runtime mutation."""
import json,math,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from shapely import affinity
from shapely.geometry import Point,box
from shapely.ops import unary_union
from shapely.vectorized import contains
HERE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(HERE))
from mapping_evidence import endpoint_evidence,self_hit_mask
OUT=Path(__file__).with_suffix('')
WORLD=HERE.parents[3]/'src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/resource/worlds/big_arena_world.sdf'

def geometry():
 shapes=[]
 for model in ET.parse(WORLD).findall('.//world/model'):
  if model.get('name')=='arena_ground':continue
  pose=list(map(float,model.findtext('pose','0 0 0 0 0 0').split()))
  for geom in model.findall('.//collision/geometry'):
   if geom.find('box') is not None:
    sx,sy,_=map(float,geom.findtext('box/size').split());s=box(-sx/2,-sy/2,sx/2,sy/2)
   elif geom.find('cylinder') is not None:s=Point(0,0).buffer(float(geom.findtext('cylinder/radius')),resolution=32)
   else:continue
   shapes.append(affinity.translate(affinity.rotate(s,pose[5],use_radians=True),pose[0],pose[1]))
 return unary_union(shapes)
G=geometry();CORE=G.buffer(-.10)

def location_metrics(free,origin,res,xy):
 col,row=np.floor((np.asarray(xy)-origin)/res).astype(int)
 distances=ndimage.distance_transform_edt(free)*res
 rr,cc=np.nonzero(~free)
 index=int(np.argmin((cc-col)**2+(rr-row)**2))
 nearest=(origin+(np.array([cc[index],rr[index]])+.5)*res).tolist()
 return {'pose_cell':[int(col),int(row)],'pose_cell_free':bool(free[row,col]),'strict_clearance':float(distances[row,col]),'is_free_at_inflation_075':bool(distances[row,col]>=.75),'nearest_nonfree_cell_center':nearest,'nearest_nonfree_center_distance':float(np.linalg.norm(np.asarray(nearest)-xy))}

def footprint_raster_replay(unknown,origin,res,pose,yaw):
 yy,xx=np.indices(unknown.shape);xy=np.stack([origin[0]+(xx+.5)*res,origin[1]+(yy+.5)*res],axis=-1);within=np.linalg.norm(xy-pose,axis=-1)<=.2
 rows=[]
 for step in (.05,.025,.0125):
  grid=np.arange(-.2,.2+step*.25,step);x,y=np.meshgrid(grid,grid);inside=x*x+y*y<=.04+1e-10;body=np.column_stack([x[inside],y[inside]]).astype(np.float32)
  c,s=np.cos(yaw),np.sin(yaw);world=body@np.array([[c,s],[-s,c]])+pose;cells=np.floor((world-origin)/res).astype(int);mask=np.zeros(unknown.shape,bool);mask[cells[:,1],cells[:,0]]=True
  rows.append({'body_sample_step':step,'sample_count':len(body),'world_cells':int(mask.sum()),'unknown_cell_centers_within_actual_020_disk':int((unknown&within).sum()),'those_unknown_cells_covered':int((mask&unknown&within).sum())})
 return rows

def map_audit(name):
 p=HERE/'validation/2026-12-02'/name
 a=np.load(str(p)+'.map.npz');data=a['data'];res=float(a['resolution']);origin=a['origin']
 rows=np.genfromtxt(str(p)+'.csv',delimiter=',',names=True);xy=np.array([rows[-1]['x'],rows[-1]['y']]);free=(data>=0)&(data<=25);unknown=data<0;occupied=data>=65
 yy,xx=np.indices(data.shape);worldx=origin[0]+(xx+.5)*res;worldy=origin[1]+(yy+.5)*res
 gt=contains(G,worldx,worldy);gtc=ndimage.distance_transform_edt(~gt)*res
 ul,n=ndimage.label(unknown,structure=np.ones((3,3)));sizes=np.bincount(ul.ravel())
 isolated=unknown&(sizes[ul]<=9)
 local=np.hypot(worldx-xy[0],worldy-xy[1])<=1.
 ir,ic=np.nonzero(local&unknown)
 tofree=ndimage.distance_transform_edt(~free)*res
 details=[]
 for row,col in zip(ir,ic):
  details.append({'center':[float(worldx[row,col]),float(worldy[row,col])],'component_cells':int(sizes[ul[row,col]]),'nearest_free_cell_distance':float(tofree[row,col]),'sdf_clearance':float(Point(worldx[row,col],worldy[row,col]).distance(G))})
 details.sort(key=lambda d:math.dist(d['center'],xy))
 report={'map':name,'pose':xy.tolist(),'resolution':res,'value_counts':dict(zip(*[i.tolist() for i in np.unique(data,return_counts=True)])),**location_metrics(free,origin,res,xy),'unknown_within_1m':len(details),'unknown_components_le_9_cells_within_1m':int(np.count_nonzero(local&isolated)),'nearest_unknown_details':details[:20],'unknown_nearest_free_distance_percentiles':np.percentile(tofree[local&unknown],[0,50,95,100]).tolist() if np.any(local&unknown) else [],'false_free_inside_10cm_solid_area':float(np.count_nonzero(free&contains(CORE,worldx,worldy))*res**2),'diagnostic_only_grid_dilation':[]}
 for radius in (.025,.05,.075,.10):
  # Upper bound only: this is not proposed production behavior and has no endpoint provenance.
  dil=(ndimage.distance_transform_edt(~free)*res<=radius+1e-8)&~occupied
  expanded=free|dil
  report['diagnostic_only_grid_dilation'].append({'radius':radius,**location_metrics(expanded,origin,res,xy),'new_free_area':float(np.count_nonzero(expanded&~free)*res**2),'new_free_inside_10cm_solid_area':float(np.count_nonzero(expanded&~free&contains(CORE,worldx,worldy))*res**2)})
 report['current_pose_footprint_raster_replay']=footprint_raster_replay(unknown,origin,res,xy,float(rows[-1]['yaw']))
 return report

def replay():
 a=np.load(HERE/'validation/2026-12-02/lidar_height_audit.npz');raw,times,od=a['raw'],a['times'],a['odom'];od=od[np.argsort(od[:,0])];_,ix=np.unique(od[:,0],return_index=True);od=od[ix]
 valid=(times>=od[0,0])&(times<=od[-1,0]);times,raw=times[valid],raw[valid]
 poses=np.array([np.interp(times,od[:,0],od[:,i]) for i in range(1,4)]).T;rots=Slerp(od[:,0],Rotation.from_quat(od[:,4:8]))(times)
 results=[]
 for radius in (0.,.025,.05):
  records=[]
  ang=np.linspace(0,2*np.pi,16,endpoint=False)
  offsets=np.zeros((1,2)) if radius==0 else np.vstack([np.zeros((1,2)),np.column_stack([np.cos(ang),np.sin(ang)])*radius])
  for k,(rawpoints,pos,rot) in enumerate(zip(raw,poses,rots)):
   pts=rawpoints.astype(float)+[0,0,.506];rr=np.linalg.norm(pts[:,:2],axis=1);valid=np.isfinite(pts).all(1)&(rr<=12)&~self_hit_mask(pts,.35,.30,.7)
   solid=pts[valid&(pts[:,2]>=.1)];ground=pts[valid&(pts[:,2]>=-.03)&(pts[:,2]<.1)]
   patches=(ground[:,:2,None]+offsets.T[None,:,:]).transpose(0,2,1).reshape(-1,2)
   if len(solid):patches=patches[cKDTree(solid[:,:2]).query(patches)[0]>=.1]
   # Deduplicate body xy at 1mm only for fair support counts; map cells are world-aligned.
   if len(patches):
    _,ix=np.unique(np.round(patches*1000).astype(int),axis=0,return_index=True);patches=patches[ix]
   world=rot.apply(np.column_stack([patches,np.zeros(len(patches))]))+pos
   inside=contains(G,world[:,0],world[:,1]);core=contains(CORE,world[:,0],world[:,1])
   # Approximate world-aligned evidence cell footprints as actual map production would.
   cells=np.floor((world[:,:2]+[20,15])/.05).astype(int);cells=np.unique(cells,axis=0)
   centers=(cells+.5)*.05-[20,15]
   center_inside=contains(G,centers[:,0],centers[:,1]);center_core=contains(CORE,centers[:,0],centers[:,1])
   records.append({'frame':k,'evidence_xy':len(world),'falsefree_point_inside_sdf':int(inside.sum()),'falsefree_point_inside_sdf_eroded10cm':int(core.sum()),'mapped_free_cells':len(cells),'free_cell_centers_inside_sdf':int(center_inside.sum()),'free_cell_centers_inside_sdf_eroded10cm':int(center_core.sum()),'nearest_ground_radius':float(np.min(np.linalg.norm(ground[:,:2],axis=1)))})
  results.append({'support_radius':radius,'offsets_per_ground_hit':len(offsets),'re_guarded_against_unthinned_solids':True,'frames':records,'max_point_falsefree_core':max(r['falsefree_point_inside_sdf_eroded10cm'] for r in records),'max_cell_center_falsefree_core':max(r['free_cell_centers_inside_sdf_eroded10cm'] for r in records),'mean_mapped_free_cells':float(np.mean([r['mapped_free_cells'] for r in records])),'max_surface_falsefree_cell_centers':max(r['free_cell_centers_inside_sdf'] for r in records)})
 return results

def no_expansion_replay():
 a=np.load(HERE/'validation/2026-12-02/lidar_height_audit.npz');raw,times,od=a['raw'],a['times'],a['odom'];od=od[np.argsort(od[:,0])];_,ix=np.unique(od[:,0],return_index=True);od=od[ix]
 valid=(times>=od[0,0])&(times<=od[-1,0]);times,raw=times[valid],raw[valid]
 positions=np.array([np.interp(times,od[:,0],od[:,i]) for i in range(1,4)]).T;rots=Slerp(od[:,0],Rotation.from_quat(od[:,4:8]))(times);rows=[]
 def cells(world):return set(map(tuple,np.floor((world[:,:2]+[20,15])/.05).astype(int)))
 for k,(rawpoints,pos,rot) in enumerate(zip(raw,positions,rots)):
  evidence=endpoint_evidence(rawpoints+[0,0,.506],footprint_radius=0.);new=evidence[evidence[:,3]==0]
  _,ix=np.unique(np.floor(new[:,:2]/.05).astype(int),axis=0,return_index=True);old=new[np.sort(ix)]
  world_new=rot.apply(new[:,:3])+pos;world_old=rot.apply(old[:,:3])+pos;newcells,oldcells=cells(world_new),cells(world_old)
  extra=np.array(list(newcells-oldcells));centers=(extra+.5)*.05-[20,15] if len(extra) else np.empty((0,2))
  rows.append({'frame':k,'old_ground_body_samples':len(old),'new_ground_real_samples':len(new),'old_free_world_cells':len(oldcells),'new_free_world_cells':len(newcells),'real_world_cells_previously_discarded':len(extra),'retained_cell_centers_inside_sdf':int(contains(G,centers[:,0],centers[:,1]).sum()),'retained_cell_centers_inside_sdf_core10cm':int(contains(CORE,centers[:,0],centers[:,1]).sum()),'new_raw_endpoints_inside_sdf_core10cm':int(contains(CORE,world_new[:,0],world_new[:,1]).sum())})
 return {'height':.506,'footprint_disabled_for_ground_comparison':True,'frames':rows,'mean_old_free_world_cells':float(np.mean([r['old_free_world_cells'] for r in rows])),'mean_new_free_world_cells':float(np.mean([r['new_free_world_cells'] for r in rows])),'mean_real_world_cells_previously_discarded':float(np.mean([r['real_world_cells_previously_discarded'] for r in rows])),'total_new_raw_endpoints_in_sdf_core10cm':sum(r['new_raw_endpoints_inside_sdf_core10cm'] for r in rows),'total_retained_cell_centers_in_sdf_core10cm':sum(r['retained_cell_centers_inside_sdf_core10cm'] for r in rows)}

def main():
 report={'scope':__doc__,'limitations':['Map NPZ contains class labels only, not raw historical ground hit locations/logodds. Distance to actual baseline endpoints cannot be recovered.','Map capture has no source stamp and baseline ends while starting a new goal; its latest map may lag current pose by the 1.5s publication period. Current-pose footprint raster replay isolates aliasing geometrically but does not establish publication timing.','40 recorded raw frames are at one stationary v3 view; replay cannot prove behavior over the full moving arena.','Grid dilation is diagnostic only and is not a proposed map edit.','Finite ground support assumes a locally supported ground surface; one isolated hit alone does not certify an entire disk.'],'maps':[map_audit(n) for n in ('exploration_height_baseline_180','exploration_complete_v3')],'recorded_raw_replay':replay(),'implemented_no_expansion_replay':no_expansion_replay()}
 OUT.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({'maps':[{k:v for k,v in m.items() if k not in ('nearest_unknown_details','diagnostic_only_grid_dilation')} for m in report['maps']],'replay':[{k:v for k,v in r.items() if k!='frames'} for r in report['recorded_raw_replay']]},indent=2))
if __name__=='__main__':main()
