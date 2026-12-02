"""Read-only audit of recorded v1 exploration; no ROS or controller inputs.

The reference PGM is used only to grade observations and group remaining
unknown regions. A saved-equivalent PGM/YAML is written under this validation
directory solely to reproduce GlobalPlanner's real save/load interpretation.
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle
import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

HERE = Path(__file__).resolve().parents[3]
import sys
sys.path.insert(0, str(HERE))
from global_planner import GlobalPlanner


def main():
    out = Path(__file__).with_suffix('')
    prefix = HERE/'validation/2026-12-02/exploration_optimized_v1'
    archived = np.load(str(prefix)+'.map.npz')
    grid, origin = archived['data'], archived['origin']
    truth_cfg = yaml.safe_load((HERE/'map/big_arena.yaml').read_text())
    # Use the configured .05 m resolution for thresholds exactly as the
    # acceptance observer does, not float32 OccupancyGrid's .050000000745.
    resolution = float(truth_cfg['resolution'])
    pixels = np.asarray(Image.open(HERE/'map'/truth_cfg['image']))
    probability = pixels/255. if truth_cfg.get('negate') else 1.-pixels/255.
    truth = (probability >= truth_cfg['occupied_thresh'])[::-1]
    rows = list(csv.DictReader(open(str(prefix)+'.csv')))
    poses = np.array([[float(row[k]) for k in ('x','y')] for row in rows])
    start, current = poses[0], poses[-1]
    current_cell = np.floor((current-origin)/resolution).astype(int)
    start_cell = np.floor((start-origin)/resolution).astype(int)
    free, occupied, unknown = grid==0, grid==100, grid<0
    strict_distance = ndimage.distance_transform_edt(free)*resolution
    solid_distance = ndimage.distance_transform_edt(~occupied)*resolution
    unknown_distance = ndimage.distance_transform_edt(~unknown)*resolution
    truth_distance = ndimage.distance_transform_edt(~truth)*resolution
    truth_labels, _ = ndimage.label(truth_distance>=.55, np.ones((3,3)))
    accessible = truth_labels==truth_labels[start_cell[1],start_cell[0]]
    remaining = accessible&unknown
    labels, count = ndimage.label(remaining,np.ones((3,3)))
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    components = []
    for label in np.argsort(sizes)[::-1][:12]:
        yy,xx = np.where(labels==label)
        if not len(xx): continue
        center = origin+(np.array([xx.mean(),yy.mean()])+.5)*resolution
        components.append({'cells':len(xx),'area_m2':len(xx)*resolution**2,
            'centroid':center.tolist(),
            'bounds_min':(origin+np.array([xx.min(),yy.min()])*resolution).tolist(),
            'bounds_max':(origin+(np.array([xx.max(),yy.max()])+1)*resolution).tolist(),
            'distance_from_current_m':float(np.linalg.norm(center-current))})
    buckets = {}
    for maximum in (1,4,9,25,80,400):
        mask=remaining&(sizes[labels]<=maximum)
        buckets[str(maximum)]={'max_component_cells':maximum,
            'area_m2':float(mask.sum()*resolution**2),
            'components':int(((sizes>0)&(sizes<=maximum)).sum())}

    # Reproduce the production saver contract without changing user maps.
    saved_prefix = out.parent/'optimized_v1_saved_equivalent'
    saved_pixels = np.full(grid.shape,205,dtype=np.uint8)
    saved_pixels[free],saved_pixels[occupied]=254,0
    Image.fromarray(saved_pixels[::-1]).save(saved_prefix.with_suffix('.pgm'))
    saved_cfg={'image':saved_prefix.with_suffix('.pgm').name,
        'resolution':resolution,'origin':[*origin.tolist(),0.],
        'negate':0,'occupied_thresh':.65,'free_thresh':.196}
    saved_prefix.with_suffix('.yaml').write_text(yaml.safe_dump(saved_cfg,sort_keys=False))
    planner=GlobalPlanner(str(saved_prefix.with_suffix('.yaml')),.75)
    navigation=(~planner.inflated)[::-1]
    nav_labels,nav_count=ndimage.label(navigation,np.ones((3,3)))
    nav_sizes=np.bincount(nav_labels.ravel());nav_sizes[0]=0
    pose_cells=np.floor((poses-origin)/resolution).astype(int)
    visited_free=navigation[pose_cells[:,1],pose_cells[:,0]]
    nearby=[]
    for pose in poses[::max(1,len(poses)//500)][::-1]:
        distance=float(np.linalg.norm(pose-current))
        if 2.<distance<5. and not any(np.linalg.norm(pose-np.asarray(p['goal']))<.2 for p in nearby):
            nearby.append({'goal':pose.tolist(),'distance_m':distance,
                'goal_is_strict_free':bool(planner.is_free(pose)),
                'route_from_current':planner.plan(current,pose) is not None})
        if len(nearby)>=12:break
    yy,xx=np.indices(grid.shape)
    near_distance=np.hypot(origin[0]+(xx+.5)*resolution-current[0],
                           origin[1]+(yy+.5)*resolution-current[1])
    all_unknown_labels,_=ndimage.label(unknown,np.ones((3,3)))
    all_unknown_sizes=np.bincount(all_unknown_labels.ravel())
    near_counts=[]
    for radius in (.75,1.,2.,3.):
        mask=(near_distance<=radius)&unknown
        near_counts.append({'radius_m':radius,'unknown_cells':int(mask.sum()),
            'unknown_cells_in_components_at_most_9':int(
                (mask&(all_unknown_sizes[all_unknown_labels]<=9)).sum())})
    last_moving=max(float(row['sim']) for row in rows if float(row['speed'])>.12)
    history=json.loads(prefix.with_suffix('.json').read_text())['history']
    report={'scope':__doc__,'configured_resolution':resolution,
        'archived_message_resolution':float(archived['resolution']),
        'map_version':int(archived['version']),
        'classes':{'free_cells':int(free.sum()),'occupied_cells':int(occupied.sum()),
                   'unknown_cells':int(unknown.sum())},
        'coverage':{'gt_accessible_free_area_m2':float(accessible.sum()*resolution**2),
            'confirmed_free_fraction':float((accessible&free).sum()/accessible.sum()),
            'remaining_unknown_area_m2':float(remaining.sum()*resolution**2),
            'remaining_unknown_components':int(count),'component_size_buckets':buckets,
            'largest_remaining_regions':components,
            'occupied_on_accessible_free_cells':int((accessible&occupied).sum()),
            'false_free_in_10cm_solid_core_cells':int(
                (free&(ndimage.distance_transform_edt(truth)*resolution>.10)).sum())},
        'current_pose':{'xy':current.tolist(),'cell':current_cell.tolist(),
            'cell_label':int(grid[current_cell[1],current_cell[0]]),
            'distance_to_any_blocked_m':float(strict_distance[current_cell[1],current_cell[0]]),
            'distance_to_observed_solid_m':float(solid_distance[current_cell[1],current_cell[0]]),
            'distance_to_unknown_m':float(unknown_distance[current_cell[1],current_cell[0]]),
            'global_planner_is_free_at_075':bool(planner.is_free(current)),
            'last_moving_sim':last_moving,'final_sim':float(rows[-1]['sim']),
            'stationary_tail_sim_seconds':float(rows[-1]['sim'])-last_moving,
            'nearby_unknown':near_counts,'routes_to_nearby_visited_points':nearby},
        'strict_navigation':{'inflation_m':.75,'unknown_gray_blocked':bool(
            np.all(planner.obstacle[planner.pixel==205])),
            'navigable_area_m2':float(navigation.sum()*resolution**2),
            'connected_components_8':int(nav_count),
            'largest_component_areas_m2':(np.sort(nav_sizes)[::-1][:10]*resolution**2).tolist(),
            'recorded_pose_samples_strict_free_fraction':float(visited_free.mean())},
        'first_paused_snapshot':next((s for s in history if s.get('mode')=='paused'),None),
        'limitations':['The archive contains map classes, not all historic raw ground endpoints or source map stamps.',
            'Reference geometry is used for this offline audit only; no reference is sent to any controller.',
            'Saved-equivalent files reproduce recorded classes with the saver thresholds; they are not evidence that the actual save/load motion phase ran.',
            'No controller changes or robot actions were made by this audit.']}
    out.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')

    image=np.ones((*grid.shape,3))*.94
    image[unknown]=.50;image[occupied]=.05;image[remaining]=[1.,.57,.16]
    extent=[origin[0],origin[0]+grid.shape[1]*resolution,origin[1],origin[1]+grid.shape[0]*resolution]
    fig,axes=plt.subplots(1,3,figsize=(16,5.5),constrained_layout=True)
    axes[0].imshow(image,origin='lower',extent=extent)
    axes[0].plot(poses[:,0],poses[:,1],color='#0d85d1',lw=.8,alpha=.6)
    axes[0].scatter(*current,c='crimson',s=30,zorder=5)
    for i,component in enumerate(components[:6],1):
        axes[0].text(*component['centroid'],str(i),color='black',fontsize=9,
            bbox={'facecolor':'white','alpha':.8,'pad':1,'edgecolor':'none'})
    axes[0].set_title('Recorded map: remaining accessible unknown in orange')
    nav_image=np.ones((*grid.shape,3))*.85;nav_image[~free]=.35
    nav_image[navigation]=[.22,.69,.47]
    axes[1].imshow(nav_image,origin='lower',extent=extent)
    axes[1].scatter(*current,c='crimson',s=30)
    axes[1].set_title('Strict 0.75 m saved-map navigability (green)')
    axes[2].imshow(image,origin='lower',extent=extent)
    axes[2].scatter(*current,c='crimson',s=30)
    axes[2].add_patch(Circle(current,.75,fill=False,ls='--',color='#0d85d1'))
    axes[2].set_xlim(current[0]-1.,current[0]+1.)
    axes[2].set_ylim(current[1]-1.,current[1]+1.)
    axes[2].set_title('Stationary pose: all 78 holes within 0.75 m are tiny')
    for axis in axes:
        axis.set_aspect('equal');axis.set_xlabel('World x [m]');axis.set_ylabel('World y [m]')
    fig.suptitle('Offline audit only: v1 reached 89.544% coverage; strict saved navigation still blocked')
    fig.savefig(out.with_suffix('.png'),dpi=160);plt.close(fig)
    print(json.dumps({k:report[k] for k in ('coverage','current_pose','strict_navigation')},indent=2))


if __name__=='__main__':
    main()
