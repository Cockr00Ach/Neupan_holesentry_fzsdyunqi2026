#!/usr/bin/env python3
"""Run the consolidated planner against real ROS inputs, without Gazebo or serial I/O."""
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
    parser.add_argument('--rviz',action='store_true')
    parser.add_argument('--no-web',action='store_true')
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
    config=Path(args.config).expanduser().resolve()
    io_path=Path(args.io_config).expanduser().resolve()
    params=yaml.safe_load(config.read_text())['/**']['ros__parameters']
    io=yaml.safe_load(io_path.read_text())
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
    subprocess.run([sys.executable,str(ROOT/'runtime/doctor.py')],check=True)
    state={'profile':'real_ros_inputs','dry_run':args.dry_run,
           'command_topic':command,'internal_command_topic':INTERNAL,'cancel_topic':CANCEL,
           'ros_domain_id':int(os.environ.get('ROS_DOMAIN_ID','0')),
           'odometry':params['odom_topic'],'points':params['points_topic'],
           'config':str(config),'mapping':args.mapping,'serial_started':False,
           'gazebo_started':False,'physical_hardware_verified':False}
    print(json.dumps(state,indent=2),flush=True)
    if args.check:return 0
    if living('robot') or living('sim'):
        parser.error('this folder already has active services; use ./stop_robot.sh or ./stop_sim.sh first')
    logs=ROOT/'run/robot/logs';logs.mkdir(parents=True,exist_ok=True)
    STATE.write_text(json.dumps(state,indent=2)+'\n')
    record('robot',os.getpid())
    children=[];streams=[]

    def launch(name,arguments):
        stream=(logs/f'{name}.log').open('w');streams.append(stream)
        child=subprocess.Popen(arguments,stdin=subprocess.DEVNULL,stdout=stream,
                               stderr=subprocess.STDOUT,start_new_session=True)
        children.append((name,child));record('robot',child.pid)

    remap=['--ros-args','-r','/neupan_cancel:='+CANCEL,
           '-r',f'/{ns}/chassis_odometry_gt:='+str(params['odom_topic']),
           '-p','use_sim_time:=false']
    try:
        launch('bridge',[sys.executable,str(APP/'neupan_ros2_bridge.py'),
            '--ros-args','--params-file',str(config),
            '-p','use_sim_time:=false','-p','use_startup_waypoints:=false',
            '-p','publish_tf:=false','-p','relay_robot_tf:=false',
            '-p','publish_mapping_observations:='+str(args.mapping).lower(),
            '-p','use_global_planner:='+str(bool(map_path)).lower(),
            *(['-p','global_map:='+str(map_path)] if map_path else []),
            '-r',f'/{ns}/robot_base/chassis_cmd:={INTERNAL}',
            '-r','/neupan_cancel:='+CANCEL])
        launch('command_adapter',[sys.executable,str(APP/'communication/velocity_preview.py'),
            '--input-topic',INTERNAL,'--output-topic',command,
            '--timeout',str(io.get('command_timeout',.25)),
            '--max-linear',str(float(params.get('max_linear_speed',.6))*1.01),
            '--max-angular','2.0'])
        if args.mapping:
            size=io.get('mapping_size',[40.,30.]);center=io.get('mapping_center',[0.,0.])
            mapping_output=Path(args.mapping_output or io.get('mapping_output','app/map/generated/robot_mapping_latest')).expanduser()
            if not mapping_output.is_absolute():mapping_output=ROOT/mapping_output
            launch('map_builder',[sys.executable,str(APP/'web/map_builder.py'),
                '--size',*map(str,size),'--center',*map(str,center),
                '--autosave',str(mapping_output),*remap])
            launch('autonomous_mapper',[sys.executable,str(APP/'autonomous_mapper.py'),
                '--robot',ns,*(['--auto'] if args.auto else []),*remap])
        if not args.no_web:
            launch('web',[sys.executable,str(APP/'web/web_server.py'),'--port',str(port),*remap])
        if args.rviz:
            launch('rviz',['bash',str(APP/'run_rviz.sh'),'-d',
                str(APP/('mapping.rviz' if args.mapping else 'neupan.rviz')),*remap])
        print(f'UI: http://127.0.0.1:{port}/'+('mapping' if args.mapping else 'nav'),flush=True)
        print('Waiting for real Odometry and sensor-frame PointCloud2. Logs: '+str(logs),flush=True)
        began=time.monotonic()
        while not args.seconds or time.monotonic()-began<args.seconds:
            for name,child in children:
                if child.poll() is not None:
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

