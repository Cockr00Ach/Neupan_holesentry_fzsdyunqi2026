#!/usr/bin/env python3
"""Actual Gazebo turn with offset tilted LiDAR, using the production bridge."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
import yaml
import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rmoss_interfaces.msg import ChassisCmd
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from processes import living

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'verification/2026-12-04'

def main():
    if os.environ.get('ROS_DOMAIN_ID')!='47':raise RuntimeError('Use ROS_DOMAIN_ID=47')
    if any(living(k) for k in ('sim','robot','sensors')):raise RuntimeError('Project services already active')
    OUT.mkdir(parents=True,exist_ok=True)
    profile=yaml.safe_load((ROOT/'config/sim_lidar.yaml').read_text())
    profile.update(mount_urdf=str(ROOT/'config/robot_mid360.urdf'),
                   body_filter=str(ROOT/'config/robot_body.yaml'),xyz=[.16,-.12,.256])
    config=OUT/'sim_offset_lidar.yaml';config.write_text(yaml.safe_dump(profile))
    env=os.environ.copy();env.update(IGN_PARTITION='fzsd2027_tilt_test',GZ_PARTITION='fzsd2027_tilt_test',
        NEUPAN_SPAWN_ROBOTS='red_standard_robot1',
        NEUPAN_BRIDGE_ARGS='-r /red_standard_robot1/robot_base/chassis_cmd:=/tilt_test/preview/chassis_cmd')
    report={'passed':False,'actual_gazebo':True,'physical_hardware_tested':False,
            'pose_source':'Gazebo chassis ground truth, not a real LiDAR estimator',
            'mount_xyz':profile['xyz'],'mount_roll_deg':-45.,'raw_clouds':0}
    rclpy.init();node=rclpy.create_node('tilted_lidar_simulation_test')
    samples=[];state={};latest={}
    def odom(m):
        q=m.pose.pose.orientation;p=m.pose.pose.position
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        samples.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.x,p.y,yaw])
    def cloud(m):report['raw_clouds']+=1
    node.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',odom,10)
    node.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',cloud,qos_profile_sensor_data)
    node.create_subscription(String,'/neupan_status',lambda m:state.update(json.loads(m.data)),10)
    node.create_subscription(OccupancyGrid,'/neupan_map',lambda m:latest.update(grid=m),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    command=node.create_publisher(ChassisCmd,'/red_standard_robot1/robot_base/chassis_cmd',10)
    def spin(duration,omega=0.):
        end=time.monotonic()+duration
        while time.monotonic()<end:
            c=ChassisCmd();c.type=ChassisCmd.VELOCITY;c.twist.angular.z=omega;command.publish(c)
            rclpy.spin_once(node,timeout_sec=.02)
    log=(OUT/'tilted_sim_launch.log').open('w')
    child=subprocess.Popen(['bash',str(ROOT/'run_sim.sh'),'--world','big_arena','--slam','--wait',
        '--headless','--nav-only','--lidar-config',str(config)],env=env,stdout=log,stderr=subprocess.STDOUT)
    try:
        deadline=time.monotonic()+75
        while len(samples)<10 or report['raw_clouds']<5 or not state or 'grid' not in latest:
            spin(.1)
            if child.poll() not in (None,0):raise RuntimeError('simulation launch failed')
            if time.monotonic()>deadline:raise RuntimeError('tilted simulation inputs timed out')
        spin(1.)
        start=len(samples);start_sim=samples[-1][0];began=time.monotonic()
        while samples[-1][0]-start_sim < 32.:
            spin(.1,.65 if samples[-1][0]-start_sim < 16. else -.65)
            if time.monotonic()-began>95:raise RuntimeError('simulation rotation took too long')
        spin(.8)
        data=np.asarray(samples[start:]);yaw=np.unwrap(data[:,3]);sweep=float(np.ptp(yaw))
        center=np.median(data[:,1:3],axis=0)
        drift=float(np.max(np.linalg.norm(data[:,1:3]-center,axis=1)))
        sensor=data[:,1:3]+np.column_stack([np.cos(yaw)*.16+np.sin(yaw)*.12,
                                           np.sin(yaw)*.16-np.cos(yaw)*.12])
        grid=latest['grid'];a=np.asarray(grid.data).reshape(grid.info.height,grid.info.width)
        ox,oy=grid.info.origin.position.x,grid.info.origin.position.y;res=grid.info.resolution
        xx,yy=np.meshgrid(ox+(np.arange(grid.info.width)+.5)*res,oy+(np.arange(grid.info.height)+.5)*res)
        under=(xx-center[0])**2+(yy-center[1])**2<.12**2
        own_occupied=int(np.count_nonzero((a==100)&under))
        report.update(yaw_sweep_rad=sweep,chassis_center_max_deviation_m=drift,
            sensor_xy_span_m=np.ptp(sensor,axis=0).tolist(),
            known_map_cells=int(np.count_nonzero(a>=0)),occupied_cells_under_center=own_occupied,
            self_returns_removed=state.get('self_returns_removed',0),
            production_raw_mount_processing=state.get('raw_mounted_points'),last_status=state)
        if sweep<2*math.pi:raise RuntimeError('did not complete a full turn')
        travel=float(np.abs(np.diff(yaw)).sum())
        report['yaw_total_travel_rad']=travel
        if travel<4*math.pi:raise RuntimeError('did not exercise full turns in both directions')
        if drift>.25:raise RuntimeError('chassis centre wandered excessively in physical Gazebo')
        if own_occupied:raise RuntimeError('chassis centre was written as an obstacle')
        if not state.get('raw_mounted_points') or state.get('self_returns_removed',0)<1:
            raise RuntimeError('production mounting/self filtering was not exercised')
        report['passed']=True
    except Exception as e:report['error']=str(e)
    finally:
        spin(.2)
        subprocess.run(['bash',str(ROOT/'stop_sim.sh')],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=20)
        try:child.wait(timeout=3)
        except subprocess.TimeoutExpired:child.terminate();child.wait()
        log.close();node.destroy_node();rclpy.shutdown()
        (OUT/'tilted_simulation.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
