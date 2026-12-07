#!/usr/bin/env python3
"""Plot recorded Gazebo samples without running or controlling the simulator."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-07/gimbal_navigation'
a=np.load(OUT/'gazebo_samples.npz');r=json.loads((OUT/'gazebo_report.json').read_text())
b,n,i=a['chassis'],a['navigation'],a['lidar_imu']
fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
ax=axes[0]
for o in json.loads((ROOT/'config/perception_test_objects.json').read_text()):
 if o['classification'] in ('floor','ceiling'):continue
 x,y=o['position'][:2];w,h=o['size'][:2]
 ax.add_patch(Rectangle((x-w/2,y-h/2),w,h,color='#636b78',alpha=.6));ax.text(x,y,o['name'],fontsize=7)
ax.plot(b[:,1],b[:,2],color='#168961',lw=1.4,label='Physical chassis centre')
for j in np.linspace(0,len(n)-1,18).astype(int):
 t,x,y,g=n[j];c=np.interp(t,b[:,0],np.unwrap(b[:,3]))
 ax.arrow(x,y,.3*np.cos(c),.3*np.sin(c),width=.012,color='#d99000',length_includes_head=True)
 ax.arrow(x,y,.4*np.cos(g),.4*np.sin(g),width=.009,color='#079cb8',length_includes_head=True)
for goal in r.get('navigation',[]):ax.plot(*goal['goal'],'*',ms=12,color='#bd3965')
ax.set(xlim=(-5,5),ylim=(-5,5),xlabel='Map X (m)',ylabel='Map Y (m)',title='Measured trajectory; orange chassis / cyan gimbal')
ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=8)
t0=b[0,0];ax=axes[1]
ax.plot(b[::20,0]-t0,np.unwrap(b[::20,3]),label='Physical chassis yaw',color='#d99000')
ax.plot(n[:,0]-t0,np.unwrap(n[:,3]),label='Navigation gimbal yaw',color='#079cb8')
# The verifier aligns a constant full 3D startup zero before correcting mount
# roll; a scalar yaw offset cannot undo a tilted IMU startup reference.
imu_y=np.unwrap(i[:,1]);nav_y=np.interp(i[:,0],n[:,0],np.unwrap(n[:,3]))
offset=float(np.median(nav_y[:100]-imu_y[:100]));aligned=imu_y+offset
valid=(i[:,0]>=n[0,0])&(i[:,0]<=n[-1,0]);err=np.abs(np.arctan2(np.sin(aligned-nav_y),np.cos(aligned-nav_y)))
ax.plot(i[::10,0]-t0,aligned[::10],'--',lw=.9,label='LiDAR IMU (constant 3D startup zero aligned)',color='#9658a6')
ax.set(xlabel='Simulation time (s)',ylabel='Unwrapped yaw (rad)',title='Independent chassis / gimbal rotation and translations');ax.grid(alpha=.2);ax.legend(fontsize=8)
fig.suptitle('Gazebo ground truth + production point-cloud bridge; not a physical robot acceptance test',fontsize=11)
fig.savefig(OUT/'gazebo_trajectory.png',dpi=170)
summary={'passed':r['passed'],'independent_footprint':r.get('independent_footprint'),'scene_checks':r.get('scene_world_surface_checks'),'imu_comparison':{'constant_yaw_zero_offset_rad':offset,'absolute_yaw_not_measured':True,'p95_relative_heading_error_rad':float(np.percentile(err[valid],95))}}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
