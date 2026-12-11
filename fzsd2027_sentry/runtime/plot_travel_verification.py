#!/usr/bin/env python3
"""Plot measured Gazebo trajectories and physical obstacles from a test matrix."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args();root=args.root
    names=['general','repeat','unknown','corridor_070','corridor_080','corridor_055_bypass','straight','baseline']
    fig,axes=plt.subplots(2,4,figsize=(15,9),layout='constrained')
    for ax,name in zip(axes.flat,names):
        folder=root/name
        report=json.loads((folder/'report.json').read_text())
        a=np.load(folder/'samples.npz')['chassis']
        for obj in json.loads((folder/'objects.json').read_text()):
            if obj['classification']!='obstacle':continue
            x,y=obj['position'][:2];sx,sy=obj['size'][:2]
            ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor='#444d58',edgecolor='none'))
        routes=folder/'routes.jsonl'
        if routes.exists():
            for line in routes.read_text().splitlines():
                xy=np.asarray(json.loads(line)['xy'])
                if len(xy):ax.plot(*xy.T,color='#6bb693',lw=.7,ls='--',alpha=.5)
        segments=np.stack([a[:-1,1:3],a[1:,1:3]],axis=1)
        lc=LineCollection(segments,cmap='plasma',norm=plt.Normalize(0,1.4),linewidths=2)
        lc.set_array(a[1:,4]);ax.add_collection(lc)
        ax.scatter(*a[0,1:3],marker='o',color='#168c65',s=25,zorder=4)
        for leg in report['legs']:ax.scatter(*leg['goal'],marker='x',color='#d44444',s=28,zorder=4)
        # Show measured heading where the vehicle actually moved.
        last=a[0,1:3]
        for row in a:
            if row[4]>.35 and np.linalg.norm(row[1:3]-last)>.7:
                ax.arrow(*row[1:3],.20*np.cos(row[3]),.20*np.sin(row[3]),width=.012,color='#238bba',zorder=5)
                last=row[1:3]
        near=a[:,1:3];low=near.min(axis=0)-.9;high=near.max(axis=0)+.9
        ax.set(xlim=(low[0],high[0]),ylim=(low[1],high[1]),xlabel='X (m)',ylabel='Y (m)')
        ax.set_aspect('equal');ax.grid(alpha=.15)
        elapsed='/'.join(f"{leg['elapsed_seconds']:.1f}" for leg in report['legs'])
        clearance=report.get('independent_footprint',{}).get('minimum_separating_axis_gap',float('nan'))
        ax.set_title(f"{name}: {'PASS' if report['passed'] else 'FAIL'}\n{elapsed}s\nmin SAT separation {clearance:.3f}m",fontsize=9)
    fig.colorbar(lc,ax=axes.ravel().tolist(),label='Measured chassis speed (m/s)',shrink=.7)
    fig.suptitle('Left-mounted tilted MID360 / Gazebo ground truth / actual rectangular body checks\nBlue arrows: measured head; dashed green: global references; coloured: measured motion',fontsize=13)
    fig.savefig(root/'trajectories.png',dpi=160)
    print(root/'trajectories.png')


if __name__=='__main__':main()
