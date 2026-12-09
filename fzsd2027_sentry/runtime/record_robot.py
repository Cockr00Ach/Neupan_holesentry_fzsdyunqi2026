#!/usr/bin/env python3
"""Read-only rosbag + diagnostic capture. Never starts devices or sends controls."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message
import yaml

ROOT=Path(__file__).resolve().parents[1]
CORE=['/sensors/mid360/livox/lidar','/sensors/mid360/livox/lidar/pointcloud',
      '/sensors/mid360/livox/imu','/sensors/mid360/aft_mapped_to_init','/sensors/mid360/input_health',
      '/robot/local_odometry','/robot/odometry','/robot/lidar/points','/robot/sensors/status',
      '/fzsd2027_sentry/chassis_cmd','/red_standard_robot1/cmd_vel',
      '/fzsd2027_sentry/preview/cmd_vel','/neupan_comm_preview/cmd_vel',
      '/neupan_status','/neupan_obstacles','/neupan_scene_cloud',
      '/neupan_mapping_observations','/neupan_map','/neupan_global_map',
      '/neupan_plan','/neupan_ref_state','/neupan_initial_path','/neupan_global_path',
      '/neupan_goal','/neupan_guide','/goal_pose','/initial_path','/initialpose',
      '/neupan_set_params','/neupan_set_map','/fzsd2027_sentry/cancel',
      '/tf','/tf_static','/rosout',
      '/serial_driver/robot','/serial_driver/imu','/serial_driver/aim_target',
      '/serial/imu','/serial/gimbal_joint_state',
      '/red_standard_robot1/serial/imu','/red_standard_robot1/serial/gimbal_joint_state',
      '/red_standard_robot1/joint_states','/red_standard_robot1/robot_base/gimbal_state']
HEAVY={'sensor_msgs/msg/PointCloud2','livox_ros_driver2/msg/CustomMsg',
       'nav_msgs/msg/OccupancyGrid','nav_msgs/msg/Path','tf2_msgs/msg/TFMessage'}
ESSENTIAL=['/sensors/mid360/livox/lidar','/sensors/mid360/livox/imu',
           '/sensors/mid360/aft_mapped_to_init','/robot/odometry',
           '/robot/lidar/points','/robot/sensors/status','/neupan_status']


def clean(value):
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [clean(v) for v in value]
    return value


def snapshot(out, stage):
    dest=out/'snapshot'/stage;dest.mkdir(parents=True)
    sources=list((ROOT/'config').glob('*.yaml'))+list((ROOT/'config').glob('*.json'))+list((ROOT/'config').glob('*.urdf'))
    sources += [ROOT/'run/robot.json',ROOT/'run/sensors.json',ROOT/'verification/2026-12-07/gimbal_navigation/source_manifest.json',ROOT/'verification/2026-12-09/source_manifest.json']
    manifest=[]
    for p in sources:
        if not p.is_file():continue
        rel=p.relative_to(ROOT);target=dest/rel;target.parent.mkdir(parents=True,exist_ok=True)
        data=p.read_bytes();target.write_bytes(data)
        manifest.append({'path':str(rel),'sha256':hashlib.sha256(data).hexdigest(),'mtime':p.stat().st_mtime})
    for directory in ['run/robot/logs','run/sensors']:
        for p in (ROOT/directory).glob('*.log'):
            target=dest/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True)
            with p.open('rb') as f:
                f.seek(max(0,p.stat().st_size-256*1024));target.write_bytes(f.read())
    (dest/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


def write_summary(out, requested, error=None):
    manifest=json.loads((out/'session.json').read_text())
    bag_meta=out/'bag/metadata.yaml';counts={}
    if bag_meta.exists():
        data=yaml.safe_load(bag_meta.read_text())['rosbag2_bagfile_information']
        counts={x['topic_metadata']['name']:int(x['message_count']) for x in data.get('topics_with_message_count',[])}
    summary={'read_only':True,'control_publishers':0,'recording_error':error,
             'bag_closed':bag_meta.exists(),'session':manifest,'recorded_message_counts':counts,
             'complete_for_native_navigation':bag_meta.exists() and not error and all(counts.get(t) for t in manifest['essential_topics']),
             'missing_essential_topics':[t for t in manifest['essential_topics'] if not counts.get(t)],
             'requested_but_not_recorded':[t for t in requested if not counts.get(t)],
             'note':'Missing MCU/joint feedback is expected if tj_vision does not publish it. No feedback is fabricated. Message counts come from rosbag metadata, not the sampled JSON diagnostics.'}
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=0.,help='0 records until Ctrl+C; positive duration in seconds')
    parser.add_argument('--out',type=Path,help='new recording directory; defaults to recordings/robot_<UTC>')
    parser.add_argument('--note',default='',help='test conditions, e.g. chassis turn / gimbal turn')
    parser.add_argument('--topic',action='append',default=[],help='additional exact topic, repeatable; discovered later is supported')
    parser.add_argument('--min-free-gb',type=float,default=1.,help='stop recording before disk free space falls below this reserve')
    args=parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds<0:parser.error('--seconds must be finite and nonnegative')
    if not math.isfinite(args.min_free_gb) or args.min_free_gb<.25:parser.error('--min-free-gb must be finite and at least .25')
    if any(not t.startswith('/') or any(c.isspace() for c in t) for t in args.topic):parser.error('--topic must be an absolute ROS topic without whitespace')
    out=(args.out or ROOT/'recordings'/('robot_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))).expanduser().resolve()
    if out.exists():parser.error('output already exists; recordings are never overwritten')
    out.parent.mkdir(parents=True,exist_ok=True)
    if shutil.disk_usage(out.parent).free<args.min_free_gb*2**30:parser.error('not enough free disk space for the requested reserve')
    available=subprocess.run(['ros2','bag','record','--help'],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
    if available.returncode:parser.error('ros2 bag is unavailable; install ros-humble-rosbag2 and ros-humble-rosbag2-storage-default-plugins')
    topics=list(dict.fromkeys(CORE+args.topic))
    # Respect custom input/output topics and sensor namespaces used by this car.
    io=yaml.safe_load((ROOT/'config/robot_io.yaml').read_text())
    nav=yaml.safe_load((ROOT/'config/robot.yaml').read_text())['/**']['ros__parameters']
    sensor=yaml.safe_load((ROOT/'config/mid360.yaml').read_text());ns=sensor.get('namespace','/sensors/mid360').rstrip('/')
    topics=list(dict.fromkeys(topics+[str(io['command_topic']),str(nav['odom_topic']),str(nav['points_topic']),str(nav['goal_topic']),
                                    ns+'/livox/lidar',ns+'/livox/lidar/pointcloud',ns+'/livox/imu',ns+'/aft_mapped_to_init',ns+'/input_health']))
    essential=[t for t in ESSENTIAL if not t.startswith('/sensors/mid360/') and t not in ('/robot/odometry','/robot/lidar/points')]
    essential += [ns+'/livox/lidar',ns+'/livox/imu',ns+'/aft_mapped_to_init',str(nav['odom_topic']),str(nav['points_topic']),str(io['command_topic'])]
    out.mkdir();snapshot(out,'start')
    qos={t:{'reliability':'best_effort','durability':'volatile','history':'keep_last','depth':200} for t in topics}
    # Late recording must retain existing latched transforms/maps. All other
    # subscriptions accept reliable and best-effort publishers without backpressure.
    for t in ['/tf_static','/neupan_map','/neupan_global_map','/sensors/mid360/input_health',ns+'/input_health']:
        qos[t]={'reliability':'reliable','durability':'transient_local','history':'keep_last','depth':10}
    qos_file=out/'record_qos.yaml';qos_file.write_text(yaml.safe_dump(qos))
    command=['ros2','bag','record','-s','sqlite3','-o',str(out/'bag'),
             '--max-bag-size',str(512*1024**2),'--max-cache-size',str(64*1024**2),
             '--qos-profile-overrides-path',str(qos_file),*topics]
    session={'started_utc':datetime.now(timezone.utc).isoformat(),'note':args.note,'root':str(ROOT),
             'ros_domain_id':int(os.environ.get('ROS_DOMAIN_ID','0')),'seconds_requested':args.seconds,
             'min_free_gb':args.min_free_gb,'requested_topics':topics,'essential_topics':essential,
             'environment':{k:os.environ[k] for k in ['ROS_DISTRO','RMW_IMPLEMENTATION'] if k in os.environ},
             'cpu_count':os.cpu_count(),
             'command':command,'diagnostics_are_sampled':True,'raw_clouds_in_bag':True,'control_publishers':0}
    (out/'session.json').write_text(json.dumps(session,indent=2)+'\n')
    stopping={'value':False}
    def stop(*_):stopping['value']=True
    previous={s:signal.signal(s,stop) for s in (signal.SIGINT,signal.SIGTERM)}
    # Disable rclpy's signal handler: both rosbag flushing and metadata need the
    # normal finally path on Ctrl+C or SIGTERM.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('robot_recording_diagnostics')
    log=(out/'recorder.log').open('w');samples=(out/'samples.jsonl').open('w',buffering=1);events=(out/'events.jsonl').open('w',buffering=1)
    child=None;counts=Counter();last_sample={};subscriptions={};types={};error=None;began=time.monotonic();next_graph=0.;next_notice=0.;stdin_open=sys.stdin.isatty()
    def event(text):
        row={'receipt_wall':time.time(),'receipt_ros':node.get_clock().now().nanoseconds*1e-9,'elapsed_monotonic':time.monotonic()-began,'text':text}
        events.write(json.dumps(row,ensure_ascii=False)+'\n');print('标记：'+text,flush=True)
    def receive(msg, topic, kind, cls):
        counts[topic]+=1;now=time.monotonic()
        # Full rate and full clouds go to rosbag; the lightweight sidecar
        # samples scalar messages at 50 Hz and heavy message headers at 5 Hz.
        if now-last_sample.get(topic,0.)<(0.2 if kind in HEAVY else .02):return
        last_sample[topic]=now
        if kind in HEAVY:msg=deserialize_message(msg,cls)
        if kind in HEAVY:
            value={'header':message_to_ordereddict(msg.header) if hasattr(msg,'header') else None}
            if hasattr(msg,'width'):value.update(width=msg.width,height=msg.height,point_count=msg.width*msg.height)
            if hasattr(msg,'point_num'):value['point_count']=msg.point_num
            if hasattr(msg,'poses'):value['pose_count']=len(msg.poses)
            if hasattr(msg,'info'):value['info']=message_to_ordereddict(msg.info)
        else:value=message_to_ordereddict(msg)
        samples.write(json.dumps(clean({'topic':topic,'type':kind,'receipt_wall':time.time(),
            'receipt_ros':node.get_clock().now().nanoseconds*1e-9,'elapsed_monotonic':now-began,
            'has_source_header':hasattr(msg,'header'),'message':value}),ensure_ascii=False,allow_nan=False)+'\n')
    try:
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        print('只读录制已启动；不启动雷达/视觉/导航，不发布任何控制。\n保存到：'+str(out)+'\nCtrl+C 停止并整理；可输入“歪斜 / 卡住”等文字后回车，标记故障时刻。',flush=True)
        event('recording started: '+args.note)
        while rclpy.ok() and not stopping['value'] and (not args.seconds or time.monotonic()-began<args.seconds):
            now=time.monotonic()
            if child.poll() is not None:raise RuntimeError('rosbag recorder exited unexpectedly: '+str(child.returncode))
            if now>=next_graph:
                next_graph=now+1.
                graph=node.get_topic_names_and_types()
                (out/'topic_graph.json').write_text(json.dumps(dict(graph),indent=2)+'\n')
                for topic,kinds in graph:
                    if topic not in topics or topic in subscriptions or len(kinds)!=1:continue
                    try:kind=kinds[0];cls=get_message(kind)
                    except (ImportError,AttributeError,ValueError):continue
                    profile=QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT)
                    if topic in ('/tf_static','/neupan_map','/neupan_global_map','/sensors/mid360/input_health',ns+'/input_health'):
                        profile=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    subscriptions[topic]=node.create_subscription(cls,topic,lambda m,t=topic,k=kind,c=cls:receive(m,t,k,c),profile,raw=kind in HEAVY);types[topic]=kind
                free=shutil.disk_usage(out).free
                if free<args.min_free_gb*2**30:
                    error='disk_reserve_reached';event(error);break
                if now>=next_notice:
                    next_notice=now+5.;print(f'录制 {now-began:.0f}s | 剩余 {free/2**30:.1f} GiB | 雷达 {counts[ns+"/livox/lidar"]} | 导航 odom {counts[str(nav["odom_topic"])]} | 速度 {counts[str(io["command_topic"])]}',flush=True)
                    endpoints={}
                    for topic,_ in graph:
                        if topic not in topics:continue
                        endpoints[topic]=[{'node_name':p.node_name,'node_namespace':p.node_namespace,
                            'topic_type':p.topic_type,'reliability':str(p.qos_profile.reliability),
                            'durability':str(p.qos_profile.durability),'depth':p.qos_profile.depth}
                            for p in node.get_publishers_info_by_topic(topic)]
                    with (out/'endpoint_history.jsonl').open('a') as history:
                        history.write(json.dumps({'elapsed_monotonic':now-began,'receipt_wall':time.time(),'publishers':endpoints})+'\n')
                (out/'health.json').write_text(json.dumps({'elapsed_seconds':now-began,'free_bytes':free,'load_average':list(os.getloadavg()),'received_counts':dict(counts),'missing_essential_so_far':[t for t in essential if not counts[t]]},indent=2)+'\n')
            if stdin_open and select.select([sys.stdin],[],[],0)[0]:
                line=sys.stdin.readline()
                if line: event(line.strip() or 'operator marker')
                else:stdin_open=False
            rclpy.spin_once(node,timeout_sec=.02)
    except Exception as exc:error=str(exc);print('录制错误：'+error,file=sys.stderr,flush=True)
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                error=error or 'recorder_flush_timeout';os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        if child is not None and child.returncode not in (0,-signal.SIGINT,130):error=error or 'recorder_exit_'+str(child.returncode)
        event('recording stopped'+(': '+error if error else ''))
        samples.close();events.close();log.close()
        session.update(stopped_utc=datetime.now(timezone.utc).isoformat(),duration_seconds=time.monotonic()-began,diagnostic_received_counts=dict(counts))
        (out/'session.json').write_text(json.dumps(session,indent=2)+'\n')
        snapshot(out,'end')
        node.destroy_node();rclpy.shutdown()
        for s,handler in previous.items():signal.signal(s,handler)
        info=subprocess.run(['ros2','bag','info',str(out/'bag')],capture_output=True,text=True)
        (out/'bag_info.txt').write_text(info.stdout+info.stderr)
        if info.returncode:error=error or 'bag_info_failed'
        result=write_summary(out,topics,error)
        print('\n录制已结束：'+str(out)+'\n完整点云在 bag/，配置在 snapshot/，事件在 events.jsonl。',flush=True)
        if result['missing_essential_topics']:print('本次未录到的关键话题：'+', '.join(result['missing_essential_topics']),flush=True)
        import shlex
        print('反馈时请发整个目录，可在实测结束后打包：\n'+shlex.join(['tar','-czf',str(out)+'.tar.gz','-C',str(out.parent),out.name]),flush=True)
    return 1 if error else 0


if __name__=='__main__':raise SystemExit(main())
