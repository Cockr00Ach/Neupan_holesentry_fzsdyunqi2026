#!/usr/bin/env python3
"""Run navigation with external inputs or the bundled MID360/Point-LIO pipeline."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml
from processes import living,record,stop
from sensor_config import load_profile, require_host_address
from run_mid360 import launch_arguments
from command_owners import command_publishers

ROOT=Path(__file__).resolve().parents[1]
APP=ROOT/'app'
STATE=ROOT/'run/robot.json'
CANCEL='/fzsd2027_sentry/cancel'
INTERNAL='/fzsd2027_sentry/chassis_cmd'


def send_stop(state):
    env=os.environ.copy()
    env['ROS_DOMAIN_ID']=str(state.get('ros_domain_id',0))
    subprocess.run([sys.executable,str(ROOT/'runtime/send_stop.py'),
        '--cancel-topic',CANCEL,'--chassis-topic',INTERNAL,
        '--twist-topic',state['command_topic']],env=env,timeout=8,check=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping',action='store_true',help='online mapping UI; otherwise navigation UI')
    parser.add_argument('--auto',action='store_true',help='start autonomous mapping after inputs are available')
    parser.add_argument('--map',help='aligned map_server YAML for navigation')
    parser.add_argument('--config',default=str(ROOT/'config/robot.yaml'))
    parser.add_argument('--io-config',default=str(ROOT/'config/robot_io.yaml'))
    parser.add_argument('--cmd-topic',help='Twist topic consumed by your existing communication node')
    parser.add_argument('--mapping-output',help='online map save prefix, without .pgm/.yaml')
    parser.add_argument('--dry-run',action='store_true',help='publish only to an isolated preview topic')
    parser.add_argument('--rviz',action='store_true',help='open RViz (optional; closing it keeps navigation running)')
    parser.add_argument('--with-mid360',action='store_true',help='start the bundled MID360, Point-LIO and input adapter')
    parser.add_argument('--sensors-config',default=str(ROOT/'config/mid360.yaml'))
    parser.add_argument('--no-lidar-driver',action='store_true',help='with --with-mid360, consume external current-timestamp CustomMsg/IMU')
    web=parser.add_mutually_exclusive_group()
    web.add_argument('--webpage',action='store_true',help='open the mapping/navigation page after the web server is ready')
    web.add_argument('--no-web',action='store_true',help='disable the background web server')
    parser.add_argument('--port',type=int)
    parser.add_argument('--check',action='store_true',help='inspect configuration and imports, then exit')
    parser.add_argument('--stop',action='store_true',help='cancel, send zeros, stop only recorded robot processes')
    parser.add_argument('--seconds',type=float,default=0.,help='optional bounded startup/verification duration')
    args=parser.parse_args()
    if args.stop:
        if living('robot') and STATE.exists():send_stop(json.loads(STATE.read_text()))
        print(f'Stopped {stop("robot")} owned robot processes')
        return 0
    if args.mapping and args.map:parser.error('--map is for navigation; mapping starts online')
    if args.auto and not args.mapping:parser.error('--auto requires --mapping')
    if args.seconds<0:parser.error('--seconds must be nonnegative')
    if args.no_lidar_driver and not args.with_mid360:parser.error('--no-lidar-driver requires --with-mid360')
    config=Path(args.config).expanduser().resolve()
    io_path=Path(args.io_config).expanduser().resolve()
    params=yaml.safe_load(config.read_text())['/**']['ros__parameters']
    io=yaml.safe_load(io_path.read_text())
    if io.get('command_type','geometry_msgs/msg/Twist')!='geometry_msgs/msg/Twist':
        parser.error('the external velocity interface requires geometry_msgs/msg/Twist')
    command_rate=float(io.get('command_rate_hz',50.))
    linear_sign=io.get('command_linear_sign',1)
    reference=params.get('navigation_reference','chassis')
    if io.get('command_reference','chassis')!=reference:
        parser.error('command_reference must match navigation_reference; do not rotate velocities twice')
    if type(linear_sign) is not int or linear_sign not in (-1,1):
        parser.error('command_linear_sign must be -1 or 1')
    if not 1. <= command_rate <= 200.:
        parser.error('command_rate_hz must be finite and between 1 and 200')
    if params.get('chassis_mode','velocity')!='velocity':
        parser.error('this Twist adapter supports chassis_mode=velocity only')
    if params.get('use_sim_time'):
        parser.error('real robot profile must set use_sim_time=false')
    ns=str(params.get('robot_ns','red_standard_robot1')).strip('/')
    command=('/fzsd2027_sentry/preview/cmd_vel' if args.dry_run
             else args.cmd_topic or io['command_topic'])
    port=args.port or int(io.get('web_port',8088))
    map_path=Path(args.map).expanduser().resolve() if args.map else None
    if map_path and not map_path.is_file():parser.error('map YAML does not exist')
    sensor_profile=None
    if args.with_mid360:
        try:sensor_profile=load_profile(args.sensors_config)
        except (OSError,ValueError,KeyError) as error:parser.error(str(error))
        if abs(float(params.get('lidar_height',0.))-float(sensor_profile.get('cloud_height',.506)))>1e-6:
            parser.error('robot lidar_height must match the sensor profile cloud_height')
        if sensor_profile.get('reference_mode','chassis')!=reference or str(params['base_frame'])!=sensor_profile.get('base_frame','base_footprint'):
            parser.error('navigation and sensor reference frames must match')
    diagnosis=subprocess.run([sys.executable,str(ROOT/'runtime/doctor.py'),
                    *(['--hardware'] if args.with_mid360 else [])])
    if diagnosis.returncode:
        setup_mode='--robot' if args.with_mid360 else '--interfaces-only'
        parser.exit(1, f'依赖检查失败。请在本工作区运行 ./setup.sh {setup_mode}，成功后重试。\n')
    state={'profile':'real_ros_inputs','dry_run':args.dry_run,
           'command_topic':command,'internal_command_topic':INTERNAL,'cancel_topic':CANCEL,
           'command_type':'geometry_msgs/msg/Twist','command_rate_hz':command_rate,
           'command_linear_sign':linear_sign,
           'command_reference':reference,
           'command_qos':'reliable/volatile/keep_last:1',
           'ros_domain_id':int(os.environ.get('ROS_DOMAIN_ID','0')),
           'odometry':params['odom_topic'],'points':params['points_topic'],
           'config':str(config),'mapping':args.mapping,'serial_started':False,
           'mid360_started':bool(args.with_mid360 and not args.no_lidar_driver and not args.check),
           'point_lio_started':bool(args.with_mid360 and not args.check),
           'sensor_profile':sensor_profile,
           'map_alignment_required':bool(args.with_mid360 and map_path),
           'gazebo_started':False,'physical_hardware_verified':False,
           'rviz_requested':args.rviz,'webpage_requested':args.webpage,
           'web_enabled':not args.no_web}
    print(json.dumps(state,indent=2),flush=True)
    if args.check:return 0
    if living('robot') or living('sim'):
        parser.error('this folder already has active services; use ./stop_robot.sh or ./stop_sim.sh first')
    if args.with_mid360 and living('sensors'):
        parser.error('standalone sensors already running; omit --with-mid360 or use ./stop_mid360.sh')
    owners = command_publishers(command)
    if owners:
        parser.error(f'速度话题 {command} 已有发布者：{", ".join(owners)}。'
                     '请先停止旧导航/手柄速度输出，或将其重映射到独立话题，再启动本导航。'
                     '多个节点直接发布同一速度话题会交替覆盖控制命令。')
    if map_path and living('sensors'):
        sensor_state=ROOT/'run/sensors.json'
        started=json.loads(sensor_state.read_text()) if sensor_state.exists() else {}
        if not started.get('alignment_required'):
            parser.error('existing-map navigation needs standalone sensors started with --alignment-required; '
                         'stop_mid360.sh, then run_mid360.sh --alignment-required')
    if args.with_mid360 and not args.no_lidar_driver:
        try:require_host_address(sensor_profile)
        except ValueError as error:parser.error(str(error))
    logs=ROOT/'run/robot/logs';logs.mkdir(parents=True,exist_ok=True)
    STATE.write_text(json.dumps(state,indent=2)+'\n')
    record('robot',os.getpid())
    children=[];streams=[]

    def launch(name,arguments,optional=False):
        stream=(logs/f'{name}.log').open('w');streams.append(stream)
        child=subprocess.Popen(arguments,stdin=subprocess.DEVNULL,stdout=stream,
                               stderr=subprocess.STDOUT,start_new_session=True)
        children.append((name,child,optional));record('robot',child.pid)

    remap=['--ros-args','-r','/neupan_cancel:='+CANCEL,
           '-r',f'/{ns}/chassis_odometry_gt:='+str(params['odom_topic']),
           '-p','use_sim_time:=false']
    try:
        if args.with_mid360:
            launch('sensors',launch_arguments(sensor_profile,driver=not args.no_lidar_driver,
                   alignment=bool(map_path),odom=str(params['odom_topic']),points=str(params['points_topic']),
                   map_frame=str(params['map_frame']),odom_frame=str(params['odom_frame']),
                   base_frame=str(params['base_frame'])))
        launch('bridge',[sys.executable,str(APP/'neupan_ros2_bridge.py'),
            '--ros-args','--params-file',str(config),
            '-p','use_sim_time:=false','-p','use_startup_waypoints:=false',
            '-p','publish_tf:=false','-p','relay_robot_tf:=false',
            '-p','publish_mapping_observations:='+str(args.mapping).lower(),
            '-p','use_live_global_map:='+str(args.mapping).lower(),
            '-p','use_global_planner:='+str(bool(map_path)).lower(),
            *(['-p','global_map:='+str(map_path)] if map_path else []),
            '-r',f'/{ns}/robot_base/chassis_cmd:={INTERNAL}',
            '-r','/neupan_cancel:='+CANCEL])
        launch('command_adapter',[sys.executable,str(APP/'communication/twist_output.py'),
            '--input-topic',INTERNAL,'--output-topic',command,
            '--publish-rate',str(command_rate),
            '--linear-sign',str(linear_sign),
            '--timeout',str(io.get('command_timeout',.25)),
            '--max-linear',str(float(params.get('max_linear_speed',.6))*1.01),
            '--max-angular','2.0', '--odom-topic',str(params['odom_topic']),
            '--points-topic',str(params['points_topic']),
            '--sensor-timeout',str(io.get('sensor_timeout',.35))])
        if args.mapping:
            size=io.get('mapping_size',[40.,30.]);center=io.get('mapping_center',[0.,0.])
            mapping_output=Path(args.mapping_output or io.get('mapping_output','app/map/generated/robot_mapping_latest')).expanduser()
            if not mapping_output.is_absolute():mapping_output=ROOT/mapping_output
            launch('map_builder',[sys.executable,str(APP/'web/map_builder.py'),
                '--size',*map(str,size),'--center',*map(str,center),
                '--autosave',str(mapping_output),
                '--obstacle-confirmations',str(io.get('map_obstacle_confirmations',3)),
                '--obstacle-confirmation-window',str(io.get('map_obstacle_confirmation_window',.5)),
                '--obstacle-confirmation-radius',str(io.get('map_obstacle_confirmation_radius',.85)),*remap])
            launch('autonomous_mapper',[sys.executable,str(APP/'autonomous_mapper.py'),
                '--robot',ns,*(['--auto'] if args.auto else []),*remap])
        if not args.no_web:
            launch('web',[sys.executable,str(APP/'web/web_server.py'),'--port',str(port),*remap])
        url=f'http://127.0.0.1:{port}/'+('mapping' if args.mapping else 'nav')
        if args.webpage:
            launch('webpage',[sys.executable,str(APP/'open_webpage.py'),url],optional=True)
        if args.rviz:
            launch('rviz',['bash',str(APP/'run_rviz.sh'),'-d',
                str(APP/('mapping.rviz' if args.mapping else 'neupan.rviz')),*remap],optional=True)
        if not args.no_web:
            print(f'UI: {url}'+(' (opening browser)' if args.webpage else ' (use --webpage to open browser)'),flush=True)
        if args.with_mid360:
            print('MID360 初始化期间请保持底盘和云台静止。标定进度见 '+str(logs/'sensors.log'),flush=True)
        print('Waiting for Odometry and navigation sensor PointCloud2. Logs: '+str(logs),flush=True)
        if args.with_mid360 and map_path:
            print('Existing-map navigation requires map alignment: publish /initialpose or configure a verified initial_map_pose.',flush=True)
        began=time.monotonic()
        while not args.seconds or time.monotonic()-began<args.seconds:
            for name,child,optional in children[:]:
                if child.poll() is not None:
                    if optional:
                        print(f'{name} exited ({child.returncode}); navigation continues. Log: {logs/name}.log',flush=True)
                        children.remove((name,child,optional))
                        continue
                    raise RuntimeError(f'{name} exited ({child.returncode}); see {logs/name}.log')
            time.sleep(.2)
    except KeyboardInterrupt:
        pass
    finally:
        try:send_stop(state)
        except (OSError,subprocess.TimeoutExpired):pass
        stop('robot')
        for stream in streams:stream.close()
    return 0


if __name__=='__main__':
    signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    raise SystemExit(main())

