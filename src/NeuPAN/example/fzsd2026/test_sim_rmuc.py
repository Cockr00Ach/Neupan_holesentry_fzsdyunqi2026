#!/usr/bin/env python3
"""Independent RMUC 2025 approach / ramp / platform physics observer.

Only /goal_pose and /neupan_cancel are published. STL geometry is observer-only.
No direct velocity commands, teleports, simulator changes or ground-truth map
inputs are sent to the controller. --approach-only stops at the flat ramp foot.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
from shapely.geometry import MultiPoint
from scan_pose3d import rotation_matrix

HERE = Path(__file__).resolve().parent
MODEL = HERE.parents[2]/'fzsd2026_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2025/meshes/rmuc_2025.stl'
WHEEL_RADIUS = .0758
WHEELS = np.array([[x,y,0.] for x in (-.207,.207) for y in (-.194,.194)])
BODY = np.array([[x,y,z] for x in (-.30,.30) for y in (-.25,.25) for z in (-.0758,.4242)])


class TerrainGeometry:
    """Exact mesh heights and conservative body-height obstacle projections.

    Upward surfaces <=15 degrees are supporting terrain, not wall collisions.
    Other mesh triangles are clipped to the body's height, then their complete
    XY projection is checked against the attitude-projected .6 x .5 x .5 m box.
    Wheel support samples separately reject >.10m terrain discontinuities.
    """
    def __init__(self, model=MODEL):
        dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attr','<u2')])
        raw=np.fromfile(model,dtype=dtype,offset=84)
        self.v=raw['v'].astype(float)+[14.5,8.,.2]
        cross=np.cross(self.v[:,1]-self.v[:,0],self.v[:,2]-self.v[:,0])
        norm=np.linalg.norm(cross,axis=1)
        self.normal=np.divide(cross,norm[:,None],out=np.zeros_like(cross),where=norm[:,None]>1e-10)
        self.terrain=self.normal[:,2]>=math.cos(math.radians(15.))
        self.bins={}
        # Include all geometry; local queries normally touch only tens of faces.
        for index,face in enumerate(self.v):
            lo=np.floor(face[:,:2].min(0)).astype(int)
            hi=np.floor(face[:,:2].max(0)).astype(int)
            for x in range(lo[0],hi[0]+1):
                for y in range(lo[1],hi[1]+1):
                    self.bins.setdefault((x,y),[]).append(index)

    def surface(self, xy, expected, tolerance=.25):
        ids=np.asarray(self.bins.get(tuple(np.floor(xy).astype(int)),[]),dtype=int)
        if not ids.size:return None
        ids=ids[self.terrain[ids]]
        if not ids.size:return None
        face=self.v[ids]
        a,b=face[:,1,:2]-face[:,0,:2],face[:,2,:2]-face[:,0,:2]
        den=a[:,0]*b[:,1]-a[:,1]*b[:,0]
        d=np.asarray(xy)-face[:,0,:2]
        u=np.divide(d[:,0]*b[:,1]-d[:,1]*b[:,0],den,out=np.full(ids.size,np.nan),where=np.abs(den)>1e-10)
        w=np.divide(a[:,0]*d[:,1]-a[:,1]*d[:,0],den,out=np.full(ids.size,np.nan),where=np.abs(den)>1e-10)
        z=face[:,0,2]+u*(face[:,1,2]-face[:,0,2])+w*(face[:,2,2]-face[:,0,2])
        ok=(u>=-1e-8)&(w>=-1e-8)&(u+w<=1.+1e-8)&(abs(z-expected)<=tolerance)
        if not np.any(ok):return None
        values=z[ok]
        return float(values[np.argmin(abs(values-expected))])

    @staticmethod
    def clip_height(poly, height, above):
        output=[]
        if not len(poly):return output
        for a,b in zip(poly,np.roll(poly,-1,axis=0)):
            ina=a[2]>=height if above else a[2]<=height
            inb=b[2]>=height if above else b[2]<=height
            if ina:output.append(a)
            if ina != inb:
                output.append(a+(b-a)*((height-a[2])/(b[2]-a[2])))
        return output

    def inspect(self, position, quaternion):
        rotation=rotation_matrix(quaternion)
        expected=position[2]-WHEEL_RADIUS
        ground=self.surface(position[:2],expected)
        if ground is None:raise RuntimeError('no supporting traversable STL surface near actual chassis')
        wheel_centres=WHEELS@rotation.T+position
        heights=[self.surface(p[:2],p[2]-WHEEL_RADIUS) for p in wheel_centres]
        if any(h is None for h in heights):raise RuntimeError('missing ground support at a wheel projection')
        height_range=float(max(heights)-min(heights))
        gaps=wheel_centres[:,2]-np.asarray(heights)
        body=BODY@rotation.T+position
        footprint=MultiPoint(body[:,:2]).convex_hull
        lower=max(float(body[:,2].min())-.01,ground+.035)
        upper=float(body[:,2].max())+.01
        cell=np.floor(position[:2]).astype(int)
        ids=set()
        for x in range(cell[0]-2,cell[0]+3):
            for y in range(cell[1]-2,cell[1]+3):ids.update(self.bins.get((x,y),[]))
        distance=1.0  # conservative lower bound when no relevant face is near.
        checked=0
        for index in ids:
            if self.terrain[index]:continue
            face=self.v[index]
            if face[:,2].max()<lower or face[:,2].min()>upper:continue
            poly=self.clip_height(face,lower,True)
            if len(poly)<2:continue
            poly=self.clip_height(np.asarray(poly),upper,False)
            if len(poly)<2:continue
            obstacle=MultiPoint(np.asarray(poly)[:,:2]).convex_hull
            distance=min(distance,float(footprint.distance(obstacle)))
            checked+=1
        return {'terrain_z':ground,'body_floor_clearance':float(position[2]-ground),
                'wheel_ground_min':float(min(heights)),'wheel_ground_max':float(max(heights)),
                'wheel_ground_range':height_range,'wheel_gap_min':float(gaps.min()),
                'wheel_gap_max':float(gaps.max()),'obstacle_clearance':distance,
                'obstacle_faces_checked':checked}


def euler(q):
    x,y,z,w=q
    return (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
            math.asin(float(np.clip(2*(w*y-z*x),-1.,1.))),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--approach-only',action='store_true')
    parser.add_argument('--output',default='validation/2026-12-02/rmuc_ramp')
    parser.add_argument('--timeout',type=float,default=90.,help='simulation seconds per goal')
    parser.add_argument('--min-clearance',type=float,default=.25)
    parser.add_argument('--max-tilt',type=float,default=25.,help='degrees')
    args=parser.parse_args()
    if args.timeout<=0 or args.min_clearance<0 or not 10<args.max_tilt<=35:
        parser.error('invalid timeout, clearance or tilt bound')
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Empty,String
    rclpy.init()
    node=Node('neupan_rmuc_acceptance')
    geometry=TerrainGeometry()
    rows=[];current={};status={};phase=-1;last_sample=-math.inf;last_odom_wall=None
    goals=[('flat_approach',(4.7,10.),.2)]
    if not args.approach_only:
        goals += [('platform',(4.7,11.9),.403),('descend',(4.7,10.),.2),('return',(3.4,9.5),.2)]
    pub=node.create_publisher(PoseStamped,'/goal_pose',10)
    cancel=node.create_publisher(Empty,'/neupan_cancel',10)
    columns=['leg','sim','x','y','z','qx','qy','qz','qw','roll','pitch','yaw',
             'speed','angular_speed','terrain_z','body_floor_clearance','wheel_ground_min',
             'wheel_ground_max','wheel_ground_range','wheel_gap_min','wheel_gap_max',
             'obstacle_clearance','obstacle_faces_checked','status_mode','solve_ms']
    def odom(msg):
        nonlocal last_sample,last_odom_wall
        last_odom_wall=time.monotonic()
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        xyz=np.array([p.x,p.y,p.z]);quat=np.array([q.x,q.y,q.z,q.w])
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if current and stamp<current['sim']-.01:raise RuntimeError('simulation clock rewound')
        roll,pitch,yaw=euler(quat)
        v,w=msg.twist.twist.linear,msg.twist.twist.angular
        current.update(sim=stamp,position=xyz,quaternion=quat,roll=roll,pitch=pitch,yaw=yaw,
                       speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),
                       angular_speed=math.sqrt(w.x*w.x+w.y*w.y+w.z*w.z))
        if phase<0 or stamp-last_sample<.05:return
        last_sample=stamp
        current.update(geometry.inspect(xyz,quat))
        rows.append([phase,stamp,*xyz,*quat,roll,pitch,yaw,current['speed'],current['angular_speed'],
                     *[current[k] for k in columns[14:23]],status.get('mode',''),status.get('solve_ms',0.)])
    node.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',odom,10)
    def bridge(msg):
        try:status.update(json.loads(msg.data))
        except (ValueError,TypeError):pass
    node.create_subscription(String,'/neupan_status',bridge,10)
    report={'passed':False,'legs':[],'scope':'Real goal-driven Gazebo RMUC 2025 traversal; no direct chassis control',
            'controller_ground_truth_input':False,'approach_only':args.approach_only,
            'collision_method':'Conservative nonterrain triangle projection over body height; upward <=15deg terrain excluded; wheel support separately checked',
            'collision_limits':'No Gazebo contact sensor or exact wheel mesh overlap is checked. Lower 35mm ground-contact band excluded; wheel support checks cover large drops.',
            'full_3d_contact_sensor_verified':False,'parameters':vars(args)}
    wall_end=time.monotonic()+len(goals)*args.timeout*4+90
    def spin():
        rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()>wall_end:raise RuntimeError('RMUC wall-clock deadline')
        if last_odom_wall is not None and time.monotonic()-last_odom_wall>3.:
            raise RuntimeError('RMUC odometry stopped')
        if rows:
            if max(abs(current['roll']),abs(current['pitch']))>math.radians(args.max_tilt):
                raise RuntimeError('terrain body tilt exceeds acceptance limit')
            if current['wheel_ground_range']>.10:
                raise RuntimeError('wheel support terrain discontinuity exceeds .10 m')
            if current['wheel_gap_min']<-.025 or current['wheel_gap_max']>.155:
                raise RuntimeError('wheel support height gap exceeds acceptance envelope')
            if current['obstacle_clearance']<args.min_clearance:
                raise RuntimeError('insufficient independent nonterrain mesh clearance')
    def goal(xy):
        message=PoseStamped();message.header.frame_id='map'
        message.header.stamp.sec=int(current['sim'])
        message.header.stamp.nanosec=int((current['sim']%1)*1e9)
        message.pose.position.x,message.pose.position.y=xy
        message.pose.orientation.w=1.;pub.publish(message)
    try:
        start_wall=time.monotonic()
        while not current or not status or pub.get_subscription_count()<1:
            spin()
            if time.monotonic()-start_wall>25.:raise RuntimeError('RMUC odometry/bridge/goal subscriber unavailable')
        initial_z=float(current['position'][2])
        for phase,(label,xy,terrain) in enumerate(goals):
            first=len(rows);began=current['sim'];last_send=-math.inf;settled=None
            while current['sim']-began<args.timeout:
                if current['sim']-last_send>1.:
                    active=status.get('goal')
                    if active is None or math.dist(active[:2],xy)>.02:
                        goal(xy);last_send=current['sim']
                spin()
                distance=math.dist(current['position'][:2],xy)
                actual_z=float(current['position'][2])
                stopped=(distance<.4 and current['speed']<.08 and current['angular_speed']<.15
                         and status.get('mode')=='arrived' and abs(actual_z-(terrain+WHEEL_RADIUS))<.055)
                settled=current['sim'] if stopped and settled is None else settled if stopped else None
                if settled is not None and current['sim']-settled>.8:
                    data=np.asarray([r[:23] for r in rows[first:]],dtype=float)
                    item={'phase':label,'goal':list(xy),'passed':True,
                          'sim_seconds':round(current['sim']-began,3),'actual_stop_xyz':current['position'].tolist(),
                          'expected_terrain_z':terrain,'actual_stop_tilt_degrees':float(max(abs(current['roll']),abs(current['pitch']))*180/math.pi),
                          'max_tilt_degrees':float(np.abs(data[:,9:11]).max()*180/math.pi),
                          'min_independent_mesh_clearance':float(data[:,21].min()),
                          'max_wheel_ground_range':float(data[:,18].max())}
                    report['legs'].append(item);print(json.dumps(item),flush=True);break
                if status.get('mode')=='failed':raise RuntimeError('bridge failed: '+str(status.get('event')))
            else:raise RuntimeError('RMUC goal timed out: '+label)
        max_tilt=max(max(abs(r[9]),abs(r[10])) for r in rows)*180/math.pi
        report.update(initial_chassis_z=initial_z,max_actual_tilt_degrees=max_tilt,
                      max_chassis_z=max(float(r[4]) for r in rows),min_mesh_clearance=min(float(r[21]) for r in rows))
        if not args.approach_only:
            if max_tilt<6.:raise RuntimeError('no measured >=6 degree slope traversal')
            if report['max_chassis_z']-initial_z<.15:raise RuntimeError('no measured platform height gain')
        report['passed']=True
    except Exception as error:
        report['error']=str(error);print('FAIL: '+str(error),flush=True)
    finally:
        cancel.publish(Empty())
        # Flush cancellation through DDS; do not issue motion commands.
        end=time.monotonic()+.25
        while rclpy.ok() and time.monotonic()<end:
            try:rclpy.spin_once(node,timeout_sec=.02)
            except Exception:break
        out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True)
        Path(str(out)+'.json').write_text(json.dumps(report,indent=2)+'\n')
        with Path(str(out)+'.csv').open('w') as stream:
            writer=csv.writer(stream);writer.writerow(columns);writer.writerows(rows)
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(report),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
