#!/usr/bin/env python3
"""Render the independent arena acceptance traces (no ROS required)."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('traces', nargs='+')
    parser.add_argument('--map', default=str(Path(__file__).parent / 'map/big_arena.yaml'))
    parser.add_argument('--output', default='/tmp/neupan_navigation.png')
    parser.add_argument('--title', default='PGM global guidance + NeuPAN 3D local avoidance')
    parser.add_argument('--trace-label', default=None)
    args = parser.parse_args()
    cfg_path = Path(args.map)
    cfg = yaml.safe_load(cfg_path.read_text())
    img = np.asarray(Image.open(cfg_path.parent / cfg['image']))
    x, y = cfg['origin'][:2]
    scale = cfg['resolution']
    fig = plt.figure(figsize=(15, 8), constrained_layout=True, facecolor='#f6f8fc')
    grid = fig.add_gridspec(2, 2, width_ratios=[1.6, 1])
    ax = fig.add_subplot(grid[:, 0])
    speed_ax = fig.add_subplot(grid[0, 1])
    clearance_ax = fig.add_subplot(grid[1, 1])
    ax.imshow(img, cmap='gray', origin='upper', extent=[x,x+img.shape[1]*scale,y,y+img.shape[0]*scale], vmin=0, vmax=255)
    offset = 0.
    count = 0
    min_clearance = float('inf')
    distance = 0.
    for trace in args.traces:
        a = np.genfromtxt(trace, delimiter=',', names=True)
        if not a.size:
            continue
        a = np.atleast_1d(a)
        for leg in np.unique(a['leg']):
            rows = a[a['leg']==leg]
            color = plt.get_cmap('tab20')(count % 20)
            count += 1
            ax.plot(rows['x'], rows['y'], color=color, linewidth=1.7, alpha=.90)
            ax.scatter(rows['x'][-1], rows['y'][-1], marker='o', s=22, color=color, edgecolors='white', linewidths=.6, zorder=3)
            ax.annotate(str(count), (rows['x'][-1], rows['y'][-1]), xytext=(4,4), textcoords='offset points', fontsize=8, color='#21334a')
            seconds = rows['sim']-rows['sim'][0]+offset
            speed_ax.plot(seconds, rows['speed'], color=color, linewidth=1.)
            clearance = np.minimum(rows['static_clearance'], rows['peer_clearance'])
            clearance_ax.plot(seconds, clearance, color=color, linewidth=1.)
            min_clearance = min(min_clearance, clearance.min())
            distance += np.hypot(np.diff(rows['x']), np.diff(rows['y'])).sum()
            offset = seconds[-1]+.5
        peer_path = Path(trace).with_suffix('.peers.csv')
        if peer_path.exists():
            peers = {}
            with peer_path.open() as stream:
                for row in csv.DictReader(stream):
                    peers.setdefault(row['robot'], []).append([float(row['x']),float(row['y'])])
            for robot, xy in peers.items():
                xy = np.asarray(xy)
                if np.linalg.norm(xy-xy[0],axis=1).max() > .3:
                    ax.plot(xy[:,0],xy[:,1],color='#267da8',linewidth=1.1,linestyle='--',alpha=.6)
    label = args.trace_label or f'{count} goals'
    ax.set(xlabel='x [m]', ylabel='y [m]', title=f'{label}  |  {distance:.1f} m measured travel')
    ax.set_aspect('equal')
    speed_ax.set(title='Measured chassis speed', xlabel='Simulation time [s]', ylabel='Speed [m/s]', ylim=(0,2.6))
    clearance_ax.set(title=f'Independent footprint clearance  |  minimum {min_clearance:.3f} m', xlabel='Simulation time [s]', ylabel='Clearance [m]', ylim=(0, min(5., max(1., min_clearance*5))))
    clearance_ax.axhline(0., color='#c92a2a', linewidth=1)
    for panel in (ax, speed_ax, clearance_ax):
        panel.grid(alpha=.16)
        for spine in panel.spines.values():
            spine.set_color('#cad2de')
    fig.suptitle(args.title, fontsize=16, fontweight='bold', color='#21334a')
    fig.savefig(args.output, dpi=160)
    print(args.output)


if __name__ == '__main__':
    main()
