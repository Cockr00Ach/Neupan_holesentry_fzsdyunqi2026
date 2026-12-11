"""Render the recorded arena test, without replaying commands or running ROS."""
import json
import sys
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
MAP=ROOT/'app/map/big_arena.yaml'
metadata=yaml.safe_load(MAP.read_text());image=np.asarray(Image.open(MAP.parent/metadata['image']))
stem=sys.argv[1] if len(sys.argv)>1 else 'routes'
report=json.loads((OUT/(stem+'.json')).read_text());trace=np.genfromtxt(OUT/(stem+'.csv'),delimiter=',',names=True)
fig,ax=plt.subplots(figsize=(12,9),layout='constrained')
x,y,_=metadata['origin'];resolution=metadata['resolution']
ax.imshow(image,cmap='gray',vmin=0,vmax=254,extent=[x,x+image.shape[1]*resolution,y,y+image.shape[0]*resolution])
xy=np.column_stack([trace['x'],trace['y']]);segments=np.stack([xy[:-1],xy[1:]],axis=1)
lc=LineCollection(segments,cmap='plasma',norm=plt.Normalize(0,1.4),linewidths=2.2)
lc.set_array(trace['speed'][1:]);ax.add_collection(lc)
last=xy[0]
for row in trace:
    if row['speed']>.4 and np.linalg.norm(np.array([row['x'],row['y']])-last)>3.:
        ax.arrow(row['x'],row['y'],.5*np.cos(row['yaw']),.5*np.sin(row['yaw']),width=.055,color='#167aa7')
        last=np.array([row['x'],row['y']])
for index,leg in enumerate(report['legs']):
    gx,gy=leg['goal'];ax.scatter(gx,gy,marker='x',color='#cb3445',s=45)
    ax.annotate(str(index+1),(gx,gy),xytext=(5,6 if index<5 else -14),textcoords='offset points',color='#9c1930')
ax.scatter(*xy[0],color='#139269',s=55,zorder=5)
ax.set(xlabel='Map X (m)',ylabel='Map Y (m)',xlim=(-20,20),ylim=(-15,15))
ax.set_aspect('equal');ax.grid(alpha=.13)
distance=sum(leg['metres'] for leg in report['legs']);elapsed=sum(leg['sim_seconds'] for leg in report['legs'])
clearance=min(leg['min_static_clearance'] for leg in report['legs'])
ax.set_title(f"Actual Gazebo: calibrated left MID360, travel heading, 1.2 m/s reference\n{len(report['legs'])} goals {'passed' if report['passed'] else 'FAILED'} / {distance:.2f}m in {elapsed:.2f}s / physical rectangle clearance >= {clearance:.3f}m\nBlue arrows: measured head; coloured line: measured motion; grey: PGM",fontsize=12)
fig.colorbar(lc,ax=ax,label='Measured chassis speed (m/s)',shrink=.8)
target=OUT/('trajectory.png' if stem=='routes' else stem+'_trajectory.png')
fig.savefig(target,dpi=160)
print(target)
