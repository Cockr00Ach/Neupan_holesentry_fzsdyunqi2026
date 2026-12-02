#!/usr/bin/env python3
"""Read-only raw-lidar audit of independent ground endpoint evidence.

This observer never creates a publisher or changes the running robot.  The PGM
is used exclusively for retrospective audit, never as a controller input.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from scipy.spatial import cKDTree
from shapely.geometry import Point

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))
from global_planner import GlobalPlanner
from test_sim_arena import obstacles, WORLD


def decode(msg):
    offsets = {f.name: f.offset for f in msg.fields}
    order = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [order+'f4']*3,
                      'offsets': [offsets[n] for n in ['x', 'y', 'z']],
                      'itemsize': msg.point_step})
    view = np.ndarray((msg.height, msg.width), dtype=dtype,
                      buffer=bytes(msg.data), strides=(msg.row_step,msg.point_step))
    values = np.column_stack([view[n].ravel() for n in ['x','y','z']])
    return values[np.isfinite(values).all(axis=1)]


class Observer(Node):
    def __init__(self):
        super().__init__('neupan_readonly_ground_evidence_audit')
        self.pose = None
        self.height = None
        self.frames = []
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',self.odom,10)
        self.create_subscription(String,'/neupan_status',self.status,10)
        self.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',self.raw,qos)

    def odom(self,msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.pose=np.array([p.x,p.y,yaw])

    def status(self,msg):
        data=json.loads(msg.data)
        height=data.get('lidar_height')
        if height and height>0:self.height=float(height)

    def raw(self,msg):
        if self.pose is None or self.height is None or len(self.frames)>=20:return
        values=decode(msg).astype(float)
        self.frames.append((values,self.pose.copy(),self.height))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=8.)
    parser.add_argument('--output',type=Path,default=Path(__file__).with_suffix(''))
    args=parser.parse_args()
    rclpy.init(); node=Observer(); end=time.monotonic()+args.seconds
    while time.monotonic()<end and len(node.frames)<20:rclpy.spin_once(node,timeout_sec=.05)
    frames=node.frames;node.destroy_node();rclpy.shutdown()
    if not frames:raise RuntimeError('No raw/odometry/calibration triplets received')
    ground=[]; summaries=[]; bins=np.arange(-.1,.155,.005)
    guarded={radius:[] for radius in (.05,.10,.15)}
    for raw,pose,height in frames:
        c,s=math.cos(pose[2]),math.sin(pose[2])
        world=np.column_stack([c*raw[:,0]-s*raw[:,1]+pose[0],s*raw[:,0]+c*raw[:,1]+pose[1],raw[:,2]+height])
        ranges=np.linalg.norm(raw[:,:2],axis=1)
        # Match the existing .6x.5 box plus .05 self filter; no novel clearing
        # radius or ray interpolation is introduced by this audit.
        self_hit=(abs(world[:,0]-pose[0])<=.35)&(abs(world[:,1]-pose[1])<=.30)
        low=(world[:,2]>=-.03)&(world[:,2]<.10)&(ranges<=12.)&~self_hit
        points=world[low];ground.append(points)
        obstacle=(world[:,2]>=.10)&(ranges<=12.)&~self_hit
        nearest=(cKDTree(world[obstacle,:2]).query(points[:,:2],k=1)[0]
                 if obstacle.any() else np.full(len(points),np.inf))
        for radius in guarded:guarded[radius].append(points[nearest>radius])
        histogram,_=np.histogram(world[:,2],bins)
        summaries.append({'finite':len(raw),'ground_candidates':int(low.sum()),
            'ground_z_percentiles':np.percentile(points[:,2],[0,1,25,50,75,99,100]).tolist() if len(points) else [],
            'ground_range_percentiles':np.percentile(ranges[low],[0,25,50,75,100]).tolist() if len(points) else [],
            'height_histogram':histogram.tolist(),'pose':pose.tolist(),'lidar_height':height})
    points=np.concatenate(ground)
    _,ix=np.unique(np.floor(points[:,:2]/.05).astype(int),axis=0,return_index=True)
    unique=points[np.sort(ix)]
    gp=GlobalPlanner(str(HERE/'map/big_arena.yaml'),.75)
    cells=np.floor((unique[:,:2]-gp.origin)/gp.resolution).astype(int)
    x,y=cells.T;valid=(x>=0)&(x<gp.width)&(y>=0)&(y<gp.height)
    blocked=np.zeros(len(unique),bool)
    blocked[valid]=gp.obstacle[gp.height-1-y[valid],x[valid]]
    strict=GlobalPlanner(str(HERE/'validation/2026-12-01/saved_map_threshold/strict_probe.yaml'),.75)
    saved_pixels=strict.pixel[strict.height-1-y[valid],x[valid]]
    xy_hole=np.array([-4.225,-8.575])
    distances=np.linalg.norm(unique[:,:2]-xy_hole,axis=1)
    geometry=obstacles(WORLD)
    sdf_inside=np.array([geometry.contains(Point(*xy)) for xy in unique[:,:2]])
    penetration=np.array([geometry.boundary.distance(Point(*xy)) for xy in unique[sdf_inside,:2]])
    guarded_report={}; guarded_unique={}
    for radius,values in guarded.items():
        values=np.concatenate(values)
        _,indices=np.unique(np.floor(values[:,:2]/.05).astype(int),axis=0,return_index=True)
        values=values[np.sort(indices)];guarded_unique[radius]=values
        actual_inside=np.array([geometry.contains(Point(*xy)) for xy in values[:,:2]])
        ij=np.floor((values[:,:2]-strict.origin)/strict.resolution).astype(int)
        xx,yy=ij.T;valid_points=(xx>=0)&(xx<strict.width)&(yy>=0)&(yy<strict.height)
        saved_values=strict.pixel[strict.height-1-yy[valid_points],xx[valid_points]]
        guarded_report[str(radius)]={'unique_05m_xy_cells':len(values),
            'inside_actual_sdf_occupied':int(actual_inside.sum()),
            'ground_endpoints_in_saved_unknown_cells':int((saved_values==205).sum()),
            'ground_endpoints_in_saved_occupied_cells':int((saved_values==0).sum())}
    report={'scope':'Read-only observation; no ROS publisher/control/UI operations',
        'classification':'-.03 <= bridge-referenced z < .10 m; XY range <= 12 m; exclude existing .35x.30 half-box self region',
        'endpoint_policy':'Only actual ground-return endpoints may supply free evidence; never clear the whole slanted ray solely from a ground return',
        'frames':len(frames),'summaries':summaries,'height_histogram_edges':bins.tolist(),
        'total_ground_candidates':len(points),'unique_05m_xy_cells':len(unique),
        'inside_static_pgm_occupied_cells':int(blocked.sum()),
        'inside_actual_sdf_occupied':int(sdf_inside.sum()),
        'inside_sdf_max_penetration':float(penetration.max()) if len(penetration) else 0.,
        'ground_z_percentiles_unique':np.percentile(unique[:,2],[0,1,25,50,75,99,100]).tolist(),
        'same_frame_obstacle_neighborhood_exclusion':guarded_report,
        'ground_endpoints_in_saved_unknown_cells':int((saved_pixels==205).sum()),
        'ground_endpoints_in_saved_occupied_cells':int((saved_pixels==0).sum()),
        'distance_to_historical_unknown_hole_min':float(distances.min()),
        'ground_endpoints_in_historical_hole_025m_neighborhood':int((distances<.25).sum()),
        'limitations':['Only one stationary viewpoint was captured.','The height read from status is rounded to .001 m; production should reuse the full internal calibration.','The existing .10 m ground classification is assumed; low obstacles below it need separate terrain calibration.','The unguarded low band contains vertical near-floor wall returns and must not be force-cleared.','Endpoint-free evidence must not override occupied or positive occupancy evidence, and should accumulate log-odds rather than force-clear.']}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
    np.savez_compressed(args.output.with_suffix('.npz'),ground_world=unique,
        raw=frames[-1][0],pose=frames[-1][1],lidar_height=frames[-1][2],static_occupied=blocked)
    lines=['Read-only mapping ground endpoint audit',
        '20 frames maximum; no publisher, control command, UI or process changes.',
        f'Captured frames: {len(frames)}',f'Unique .05m low-band cells: {len(unique)}',
        f'Unprotected cells inside actual static SDF: {int(sdf_inside.sum())}, max penetration {report["inside_sdf_max_penetration"]:.6f} m',
        'Same-frame raw obstacle neighborhood exclusion: '+json.dumps(guarded_report),
        f'Ground range on first frame: {summaries[0]["ground_range_percentiles"]}',
        f'Historical hole nearest current low return: {distances.min():.6f} m',
        'Recommendation: publish a separate map-only endpoint cloud after existing floor/self classification; reject endpoints within .10m XY of any same-frame un-decimated obstacle return. Do not change NeuPAN obstacle inputs. Deduplicate .05m cells and add at most one free log-odds increment per frame; preserve existing positive evidence and same-frame obstacle endpoints.',
        'Do not ray-carve the complete inclined floor ray: it can pass above a low obstacle.',
        'This current viewpoint does not observe the old .7m-away hole; ground returns start at roughly 1.03m from the sensor, so filling those near-car cells relies on observations accumulated while driving, not invented local free space.',
        *report['limitations']]
    args.output.with_suffix('.txt').write_text('\n'.join(lines)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['summaries','height_histogram_edges']},indent=2))


if __name__=='__main__':main()
