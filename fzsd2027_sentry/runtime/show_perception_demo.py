#!/usr/bin/env python3
"""Read and demonstrate an already-running Gazebo perception fixture.

Never starts/stops services or publishes real-robot Twist. The only control
publisher is a Gazebo ChassisCmd after checking domain, owned world and clock.
"""
import json,math,os,signal,sys,time
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from rmoss_interfaces.msg import ChassisCmd
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from PIL import Image
import yaml
from processes import living

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-05/live_demo'

def decode(message,names):
    fields={f.name:f for f in message.fields}
    dtype=np.dtype({'names':names,'formats':[('>f4' if message.is_bigendian else '<f4')]*len(names),
        'offsets':[fields[n].offset for n in names],'itemsize':message.point_step})
    values=np.ndarray((message.height,message.width),dtype=dtype,buffer=bytes(message.data),
        strides=(message.row_step,message.point_step))
    result=np.column_stack([values[n].ravel() for n in names])
    return result[np.isfinite(result).all(axis=1)]

def main():
    if os.environ.get('ROS_DOMAIN_ID')!='49':raise RuntimeError('Only ROS_DOMAIN_ID=49 is allowed')
    if os.environ.get('IGN_PARTITION')!='fzsd2027_perception_live':raise RuntimeError('Wrong Gazebo partition')
    commands=[p['command'] for p in living('sim')]
    if not any('perception_test_world.sdf' in c for c in commands):
        raise RuntimeError('Owned perception_test Gazebo world is not running; refusing control')
    OUT.mkdir(parents=True,exist_ok=True)
    objects=json.loads((ROOT/'config/perception_test_objects.json').read_text())
    report={'actual_gazebo':True,'physical_hardware_tested':False,'ros_domain_id':49,
        'controller':'simulation ChassisCmd only; no Twist or serial publisher',
        'raw_cloud_frames':0,'classified_frames':0,'status':{},'objects':{},'completed':False}
    samples=[];raw_snapshots=[];observations=[];latest={};clock={'t':None,'wall':None}
    for obj in objects:
        if obj['name']=='ground':continue
        report['objects'][obj['name']]={'classification':obj['classification'],'occupied_observations':0,
            'free_observations':0,'min_occupied_height':None,'max_occupied_height':None}
    rclpy.init();node=rclpy.create_node('show_perception_demo')
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        samples.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.x,p.y,angle])
    def raw(m):
        report['raw_cloud_frames']+=1
        if report['raw_cloud_frames']%10==0 and len(raw_snapshots)<40:
            a=decode(m,['x','y','z']);raw_snapshots.append(a[::max(1,len(a)//3000)])
    def classified(m):
        report['classified_frames']+=1
        a=decode(m,['x','y','z','evidence'])
        if report['classified_frames']%5==0 and len(observations)<80:
            observations.append(a[::max(1,len(a)//3000)])
        for obj in objects:
            if obj['name']=='ground':continue
            xy=np.asarray(obj['position'][:2]);half=np.asarray(obj['size'][:2])/2
            region=a[np.all(np.abs(a[:,:2]-xy)<=half+.03,axis=1)]
            stat=report['objects'][obj['name']]
            hit=region[region[:,3]==1.]
            stat['occupied_observations']+=len(hit)
            stat['free_observations']+=int(np.count_nonzero(region[:,3]==0.))
            if len(hit):
                lo,hi=float(hit[:,2].min()),float(hit[:,2].max())
                stat['min_occupied_height']=lo if stat['min_occupied_height'] is None else min(stat['min_occupied_height'],lo)
                stat['max_occupied_height']=hi if stat['max_occupied_height'] is None else max(stat['max_occupied_height'],hi)
    node.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',odom,10)
    node.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',raw,qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/neupan_mapping_observations',classified,10)
    node.create_subscription(String,'/neupan_status',lambda m:report['status'].update(json.loads(m.data)),10)
    node.create_subscription(OccupancyGrid,'/neupan_map',lambda m:latest.update(grid=m),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Clock,'/clock',lambda m:clock.update(t=m.clock.sec+m.clock.nanosec*1e-9,wall=time.monotonic()),10)
    publisher=node.create_publisher(ChassisCmd,'/red_standard_robot1/robot_base/chassis_cmd',10)
    def spin(seconds,omega=None):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if omega is not None:
                command=ChassisCmd();command.type=ChassisCmd.VELOCITY;command.twist.angular.z=omega if clock['wall'] is not None and time.monotonic()-clock['wall']<1. else 0.
                publisher.publish(command)
            rclpy.spin_once(node,timeout_sec=.02)
    began=time.monotonic()
    try:
        while clock['t'] is None or len(samples)<5 or report['classified_frames']<3 or 'grid' not in latest:
            spin(.1)
            if time.monotonic()-began>40:raise RuntimeError('Waiting for actual simulation data timed out')
        if not report['status'].get('raw_mounted_points'):raise RuntimeError('Production mounted-cloud processing is disabled')
        spin(1.,0.);start=len(samples)
        print('Actual simulation inputs ready; beginning positive-yaw sweep',flush=True)
        first=samples[-1][0];turn_began=time.monotonic()
        while True:
            spin(.1,.5)
            a=np.asarray(samples[start:])
            if len(a)>3 and np.ptp(np.unwrap(a[:,3]))>=2*math.pi:break
            if time.monotonic()-turn_began>70:raise RuntimeError('Timed out before complete simulated turn')
        spin(1.,0.)
        print('Full turn measured; beginning brief reverse sweep',flush=True)
        first=clock['t'];reverse_began=time.monotonic()
        while clock['t']-first<4.:
            spin(.1,-.4)
            if time.monotonic()-reverse_began>20:break
        spin(1.,0.)
        a=np.asarray(samples[start:]);center=np.median(a[:,1:3],axis=0)
        report.update(completed=True,full_yaw_sweep_rad=float(np.ptp(np.unwrap(a[:,3]))),
            chassis_center_max_deviation_m=float(np.max(np.linalg.norm(a[:,1:3]-center,axis=1))))
    except Exception as error:report['error']=str(error)
    finally:
        # Keep all viewers/services running, but leave the simulation chassis stopped.
        if clock['t'] is not None and report['status'].get('raw_mounted_points'):
            spin(.5,0.)
        if 'grid' in latest:
            grid=latest['grid'];a=np.asarray(grid.data,dtype=np.int16).reshape(grid.info.height,grid.info.width)
            image=np.full(a.shape,205,dtype=np.uint8);image[a==0]=254;image[a==100]=0
            Image.fromarray(np.flipud(image)).save(OUT/'map.pgm')
            (OUT/'map.yaml').write_text(yaml.safe_dump({'image':'map.pgm','resolution':grid.info.resolution,
                'origin':[grid.info.origin.position.x,grid.info.origin.position.y,0.],'negate':0,'occupied_thresh':.65,'free_thresh':.196}))
            report['known_map_cells']=int(np.count_nonzero(a>=0))
            report['occupied_map_cells']=int(np.count_nonzero(a==100))
            center=np.asarray(samples[-1][1:3]);gx=int((center[0]-grid.info.origin.position.x)/grid.info.resolution);gy=int((center[1]-grid.info.origin.position.y)/grid.info.resolution)
            radius=max(1,int(.12/grid.info.resolution))
            report['occupied_under_chassis_center']=int(np.count_nonzero(a[max(0,gy-radius):gy+radius+1,max(0,gx-radius):gx+radius+1]==100))
        np.savez_compressed(OUT/'clouds.npz',raw_sensor=np.vstack(raw_snapshots) if raw_snapshots else np.empty((0,3)),
            classified_world=np.vstack(observations) if observations else np.empty((0,4)),poses=np.asarray(samples))
        report['elapsed_wall_seconds']=time.monotonic()-began
        for stat in report['objects'].values():
            stat['observed_occupied']=stat['occupied_observations']>0
            stat['note']='No observation is not evidence of free space.' if not stat['occupied_observations'] else 'Counts are geometric ROI observations, not semantic object labels.'
        (OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        node.destroy_node();rclpy.shutdown()
    return 0 if report['completed'] else 1

if __name__=='__main__':raise SystemExit(main())
