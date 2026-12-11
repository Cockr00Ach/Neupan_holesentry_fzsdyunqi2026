#!/usr/bin/env python3
"""Plot original-bag analysis arrays; does not replay or publish messages."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);args=p.parse_args();out=args.out
reports=[json.loads(x.read_text()) for x in sorted(out.glob('robot_*.json'))]
fig,axes=plt.subplots(2,len(reports),figsize=(15,8),layout='constrained')
for col,r in enumerate(reports):
 a=np.load(out/(r['capture']+'.npz'));t0=r['first_message_epoch'];xy=a['odom_position'];t=a['odom_time']-t0
 ax=axes[0,col]
 if len(xy):
  ax.plot(xy[:,0],xy[:,1],color='#238f74',lw=1.4);ax.plot(*xy[0],'o',color='#238f74',label='start')
  for k in np.linspace(0,len(xy)-1,min(12,len(xy))).astype(int):
   angle=a['odom_yaw'][k];ax.arrow(*xy[k],.15*np.cos(angle),.15*np.sin(angle),width=.005,color='#2589c5')
 ax.set_aspect('equal',adjustable='datalim');ax.set(xlabel='Map X (m)',ylabel='Map Y (m)',title=r['capture'].removeprefix('robot_')+'\nLIO-derived positions before input fault');ax.grid(alpha=.2)
 ax=axes[1,col];ct=a['command_time']-t0;cv=np.linalg.norm(a['command_body'],axis=1)
 ax.plot(ct[::max(1,len(ct)//2000)],cv[::max(1,len(ct)//2000)],label='Planning command',color='#59b7df',lw=1)
 if len(t)>4:
  elapsed=a['odom_time'];k=np.searchsorted(elapsed,elapsed-.2,side='right')-1;valid=k>=0;j=np.flatnonzero(valid);k=k[valid]
  dt=elapsed[j]-elapsed[k];speed=np.linalg.norm(xy[j]-xy[k],axis=1)/np.maximum(dt,.001)
  ax.plot(t[j],speed,label='LIO displacement / 0.2s',color='#e5a138',lw=.9)
 for gap in r['imu_discontinuities']:
  if gap['source_gap']>1:ax.axvspan(gap['before_receipt']-t0,gap['after_receipt']-t0,color='#d94a59',alpha=.18)
 ax.set(xlabel='Seconds since first recorded message',ylabel='Translation speed (m/s)',ylim=(-.02,1.0));ax.grid(alpha=.2);ax.legend(fontsize=8)
 fit=r.get('best_motion_fit') or {}
 if fit.get('direction_fit_valid'):
  text=f"Moving samples: fitted lag {fit['lag_seconds']:.2f}s\nDirection error median {fit['direction_error_deg']['p50']:.1f} deg\nNo independent chassis ground truth"
 else:text='Too little pre-fault motion for a valid heading fit\nA stationary noisy vector has no useful bearing'
 ax.text(.02,.03,text,transform=ax.transAxes,va='bottom',fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
fig.suptitle('Original 2026-12-09 bags: commands, localization and input gaps (read-only analysis)',fontsize=14)
fig.savefig(out/'commands_and_motion.png',dpi=160)
print(out/'commands_and_motion.png')
