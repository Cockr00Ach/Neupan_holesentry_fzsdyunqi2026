#!/usr/bin/env python3
"""Read-only ROS/Gazebo/RViz audit; creates subscriptions but no control publishers.
Run after sourcing ROS/workspace: python3 rviz_dynamic_report.py --mode nav --seconds 15.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,HistoryPolicy,QoSProfile,ReliabilityPolicy
import numpy as np
from PIL import Image
import yaml
from nav_msgs.msg import OccupancyGrid,Path as RosPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


def profile(qos):
    return {key:getattr(getattr(qos,key),'name',getattr(qos,key)) for key in ['reliability','durability','history','depth']}


class Observer(Node):
    def __init__(self,mode):
        super().__init__('neupan_readonly_rviz_audit')
        self.clock=None
        self.started_wall=time.monotonic()
        self.first_map_delay=None
        self.map_messages=[]
        self.clock_reset=None
        self.traffic=defaultdict(lambda:{'wall':[],'stamps':[],'ages':[],'frames':set(),'last':{}})
        self.transforms={}
        self.map_topic='/neupan_map' if mode=='mapping' else '/neupan_global_map'
        sensor=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        latched=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Clock,'/clock',self.on_clock,sensor)
        self.create_subscription(OccupancyGrid,self.map_topic,lambda m:self.on_map(m),latched)
        for topic in ['/neupan_plan','/neupan_ref_state','/neupan_initial_path']:
            self.create_subscription(RosPath,topic,lambda m,t=topic:self.on_path(t,m),sensor)
        for topic in ['/neupan_obstacles','/red_standard_robot1/livox/lidar']:
            self.create_subscription(PointCloud2,topic,lambda m,t=topic:self.on_cloud(t,m),sensor)
        self.create_subscription(TFMessage,'/tf',lambda m:self.on_tf('/tf',m),sensor)
        self.create_subscription(TFMessage,'/tf_static',lambda m:self.on_tf('/tf_static',m),latched)
        self.create_subscription(String,'/red_standard_robot1/robot_description',self.on_description,latched)

    def on_clock(self,msg):
        next_clock=seconds(msg.clock)
        if self.clock is not None and next_clock<self.clock-.5:
            self.clock_reset={'previous':self.clock,'next':next_clock}
        self.clock=next_clock

    def record(self,topic,stamp=None,frame=None,**payload):
        row=self.traffic[topic]
        row['wall'].append(time.monotonic())
        if stamp is not None:
            value=seconds(stamp);row['stamps'].append(value)
            if self.clock is not None:row['ages'].append(self.clock-value)
        if frame:row['frames'].add(frame)
        row['last']=payload

    def on_map(self,msg):
        if self.first_map_delay is None:self.first_map_delay=time.monotonic()-self.started_wall
        self.map_messages.append(msg)
        values=msg.data
        self.record(self.map_topic,msg.header.stamp,msg.header.frame_id,width=msg.info.width,height=msg.info.height,
                    resolution=msg.info.resolution,origin=[msg.info.origin.position.x,msg.info.origin.position.y],
                    occupied=sum(v>=65 for v in values),free=values.count(0),unknown=values.count(-1))

    def on_path(self,topic,msg):
        self.record(topic,msg.header.stamp,msg.header.frame_id,poses=len(msg.poses))

    def on_cloud(self,topic,msg):
        self.record(topic,msg.header.stamp,msg.header.frame_id,width=msg.width,height=msg.height,points=msg.width*msg.height)

    def on_tf(self,topic,msg):
        if not msg.transforms:return
        newest=max(msg.transforms,key=lambda t:seconds(t.header.stamp))
        self.record(topic,newest.header.stamp,transforms=len(msg.transforms))
        for transform in msg.transforms:
            pair=transform.header.frame_id+' -> '+transform.child_frame_id
            if pair not in self.transforms:self.transforms[pair]={'topic':topic,'count':0,'stamps':[]}
            row=self.transforms[pair];row['count']+=1;row['stamps'].append(seconds(transform.header.stamp))

    def on_description(self,msg):
        self.record('/red_standard_robot1/robot_description',characters=len(msg.data))

    def snapshot(self,duration):
        output={}
        for topic,row in self.traffic.items():
            wall=row['wall'];stamps=row['stamps'];ages=sorted(row['ages'])
            unique=sorted(set(stamps))
            publishers=self.get_publishers_info_by_topic(topic)
            subscribers=self.get_subscriptions_info_by_topic(topic)
            output[topic]={'messages':len(wall),'wall_hz':round((len(wall)-1)/(wall[-1]-wall[0]),2) if len(wall)>1 else 0,
                           'stamp_hz':round((len(unique)-1)/(unique[-1]-unique[0]),2) if len(unique)>1 else 0,
                           'latest_stamp':stamps[-1] if stamps else None,'last':row['last'],'frames':sorted(row['frames']),
                           'age_p95_sim_seconds':round(ages[min(len(ages)-1,int(.95*len(ages)))],4) if ages else None,
                           'publishers':[{'node':p.node_namespace.rstrip('/')+'/'+p.node_name,'qos':profile(p.qos_profile)} for p in publishers],
                           'rviz_subscribers':[{'node':p.node_namespace.rstrip('/')+'/'+p.node_name,'qos':profile(p.qos_profile)} for p in subscribers if 'rviz' in p.node_name and p.node_name!=self.get_name()],
                           'other_subscribers':[{'node':p.node_namespace.rstrip('/')+'/'+p.node_name,'qos':profile(p.qos_profile)} for p in subscribers if p.node_name!=self.get_name() and 'rviz' not in p.node_name]}
        tf={}
        for pair,row in self.transforms.items():
            unique=sorted(set(row['stamps']))
            tf[pair]={'topic':row['topic'],'count':row['count'],'latest_stamp':row['stamps'][-1],
                      'stamp_hz':round((len(unique)-1)/(unique[-1]-unique[0]),2) if len(unique)>1 else 0}
        return {'wall_duration_seconds':duration,'last_sim_clock':self.clock,'topics':output,'tf_edges':tf}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',choices=['mapping','nav'],default='nav')
    parser.add_argument('--map-yaml',default=str(Path(__file__).resolve().parents[2]/'map/big_arena.yaml'))
    parser.add_argument('--seconds',type=float,default=15.)
    parser.add_argument('--output',default=str(Path(__file__).with_suffix('')))
    args=parser.parse_args()
    rclpy.init();node=Observer(args.mode);start=time.monotonic()
    while time.monotonic()-start<args.seconds and node.clock_reset is None:rclpy.spin_once(node,timeout_sec=.05)
    result=node.snapshot(time.monotonic()-start);result['mode']=args.mode
    result['late_join_first_map_delay_seconds']=node.first_map_delay
    result['clock_reset']=node.clock_reset
    result['steady_state_frequency_claim']=node.clock_reset is None
    if node.map_messages:
        map_yaml=Path(args.map_yaml).resolve();cfg=yaml.safe_load(map_yaml.read_text())
        image=Path(cfg['image']);image=image if image.is_absolute() else map_yaml.parent/image
        pixel=np.asarray(Image.open(image),dtype=np.float64)
        probability=pixel/255. if cfg.get('negate',0) else 1.-pixel/255.
        expected=np.full(pixel.shape,-1,dtype=np.int8)
        expected[probability<=cfg.get('free_thresh',.196)]=0
        expected[probability>=cfg.get('occupied_thresh',.65)]=100
        expected=expected[::-1]
        message=node.map_messages[-1];actual=np.asarray(message.data,dtype=np.int8).reshape(message.info.height,message.info.width)
        matches=actual.shape==expected.shape
        mismatch=int(np.count_nonzero(actual!=expected)) if matches else None
        metadata_ok=(message.info.width==pixel.shape[1] and message.info.height==pixel.shape[0] and
                     np.isclose(message.info.resolution,cfg['resolution']) and
                     np.allclose([message.info.origin.position.x,message.info.origin.position.y],cfg['origin'][:2]))
        result['loaded_pgm_comparison']={'yaml':str(map_yaml),'pgm':str(image),'actual_shape':list(actual.shape),
            'expected_shape':list(expected.shape),'mismatching_cells':mismatch,'metadata_match':bool(metadata_ok),
            'exact_content_match':bool(matches and mismatch==0),'first_map_stamp':seconds(node.map_messages[0].header.stamp)}
        np.savez_compressed(Path(args.output).with_suffix('.map.npz'),actual=actual,expected=expected)
    configuration=Path(__file__).resolve().parents[2]/'neupan.rviz'
    config=yaml.safe_load(configuration.read_text())
    result['rviz_map_layers']=[{'name':d['Name'],'enabled':bool(d['Enabled'] and d['Value']),'topic':d['Topic']['Value'],
            'reliability':d['Topic']['Reliability Policy'],'durability':d['Topic']['Durability Policy']}
            for d in config['Visualization Manager']['Displays'] if d.get('Class')=='rviz_default_plugins/Map']
    result['rviz_fixed_frame']=config['Visualization Manager']['Global Options']['Fixed Frame']
    by_name={d['Name']:d for d in config['Visualization Manager']['Displays']}
    result['default_cloud_layers']={name:{'enabled':bool(by_name[name]['Enabled']),'value':bool(by_name[name]['Value']),
        'topic':by_name[name]['Topic']['Value']} for name in ['LaserScan','PointCloud2','NeuPAN Obstacles']}
    result['rviz_time_panel']=next(p for p in config['Panels'] if p.get('Name')=='Time')
    raw=result['topics'].get('/red_standard_robot1/livox/lidar',{})
    filtered=result['topics'].get('/neupan_obstacles',{})
    result['input_chain_checks']={'latched_pgm_content_matches':result.get('loaded_pgm_comparison',{}).get('exact_content_match',False),
        'filtered_cloud_in_map_frame':filtered.get('frames')==['map'],
        'rviz_subscribes_filtered_cloud':bool(filtered.get('rviz_subscribers')),
        'rviz_raw_cloud_subscription_disabled':not raw.get('rviz_subscribers'),
        'map_to_odom_present':'map -> odom' in result['tf_edges'],
        'odom_to_robot_present':'odom -> base_footprint' in result['tf_edges'],
        'scene_clock_did_not_reset':node.clock_reset is None}
    result['verification_scope']='ROS input chain and RViz configuration/subscriptions only; native pixels have not been visually verified'
    processes=subprocess.run(['ps','-eo','pid,ppid,etimes,args'],capture_output=True,text=True,check=True).stdout
    result['processes']=[line for line in processes.splitlines() if re.search(r'(^|\s)(rviz2|ign gazebo|python3 .*test_sim_mapping.py)(\s|$)',line)]
    logfile=Path('/tmp/neupan_run/rviz.log');result['rviz_log']=logfile.read_text(errors='replace') if logfile.exists() else 'missing'
    result['native_visual_confirmation']='not_verified: native CUA unavailable; topics and logs do not prove pixels rendered'
    result['shader_link_warning_present']='active samplers with a different type' in result['rviz_log']
    output=Path(args.output);output.parent.mkdir(parents=True,exist_ok=True)
    output.with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n')
    lines=['Read-only '+args.mode+' RViz audit',f'Latest simulation clock: {result["last_sim_clock"]}',
           'Processes:',*result['processes'],'Topics:']
    for topic,data in result['topics'].items():lines.append(f'{topic}: {data["messages"]} messages, {data["wall_hz"]} Hz wall / {data["stamp_hz"]} Hz simulation, frames={data["frames"]}, last={data["last"]}')
    lines.extend(['Verification scope: '+result.get('verification_scope','input chain only'),'Input chain checks: '+json.dumps(result.get('input_chain_checks')),'Default cloud layers: '+json.dumps(result.get('default_cloud_layers')),'RViz time panel: '+json.dumps(result.get('rviz_time_panel')),'Late join first map delay: '+str(result.get('late_join_first_map_delay_seconds')),'Loaded PGM comparison: '+json.dumps(result.get('loaded_pgm_comparison')),'RViz map layers: '+json.dumps(result.get('rviz_map_layers')),'TF edges:',json.dumps(result['tf_edges'],indent=2),'Native visual confirmation: '+result['native_visual_confirmation'],'Shader sampler warning present: '+str(result['shader_link_warning_present']),'RViz log:',result['rviz_log']])
    output.with_suffix('.txt').write_text('\n'.join(lines)+'\n');print('\n'.join(lines),flush=True)
    node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
