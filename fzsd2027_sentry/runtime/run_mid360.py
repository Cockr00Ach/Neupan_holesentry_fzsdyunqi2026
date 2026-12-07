#!/usr/bin/env python3
"""Run MID360 and Point-LIO independently of navigation and chassis commands."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from processes import living, record, stop
from sensor_config import ROOT, host_addresses, load_profile, require_host_address


def launch_arguments(profile, *, driver=True, alignment=False, odom='/robot/odometry',
                     points='/robot/lidar/points', map_frame='map', odom_frame='odom', base_frame=None):
    base_frame = base_frame or profile.get('base_frame','base_footprint')
    return ['ros2', 'launch', 'fzsd_sentry_hardware', 'mid360_lio.launch.py',
            'config_file:=' + profile['profile_path'], 'start_driver:=' + str(driver).lower(),
            'alignment_required:=' + str(alignment).lower(), 'odom_topic:=' + odom,
            'points_topic:=' + points, 'map_frame:=' + map_frame,
            'odom_frame:=' + odom_frame, 'base_frame:=' + base_frame]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(ROOT / 'config/mid360.yaml'))
    parser.add_argument('--no-driver', action='store_true', help='consume external CustomMsg/IMU with current timestamps instead of opening MID360')
    parser.add_argument('--alignment-required', action='store_true', help='wait for /initialpose before map-frame navigation outputs')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--stop', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.)
    args = parser.parse_args()
    if args.stop:
        print(f'Stopped {stop("sensors")} owned sensor processes'); return 0
    if args.seconds < 0: parser.error('--seconds must be nonnegative')
    try: profile = load_profile(args.config)
    except (OSError, ValueError, KeyError) as error: parser.error(str(error))
    diagnosis = subprocess.run([sys.executable, str(ROOT / 'runtime/doctor.py'), '--hardware'])
    if diagnosis.returncode:
        parser.exit(1, '依赖检查失败。请在本工作区运行 ./setup.sh --robot，成功后重试。\n')
    report = {'lidar_ip': profile['lidar_ip'], 'host_ip': profile['host_ip'],
              'host_ip_assigned': profile['host_ip'] in host_addresses(),
              'driver_started': not args.no_driver and not args.check,
              'serial_started': False, 'controller_started': False,
              'alignment_required': args.alignment_required,
              'launch': launch_arguments(profile, driver=not args.no_driver, alignment=args.alignment_required)}
    print(json.dumps(report, indent=2), flush=True)
    if args.check: return 0
    if living('sensors') or living('robot') or living('sim'):
        parser.error('this folder already has active services; stop them before starting another sensor stack')
    if not args.no_driver:
        try: require_host_address(profile)
        except ValueError as error: parser.error(str(error))
    (ROOT / 'run').mkdir(exist_ok=True)
    (ROOT / 'run/sensors.json').write_text(json.dumps({**report, 'profile': profile}, indent=2)+'\n')
    log_path = ROOT / 'run/sensors/sensors.log'; log_path.parent.mkdir(parents=True, exist_ok=True)
    record('sensors', os.getpid())
    with log_path.open('w') as log:
        child = subprocess.Popen(report['launch'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record('sensors', child.pid)
        try:
            began = time.monotonic()
            while not args.seconds or time.monotonic() - began < args.seconds:
                if child.poll() is not None:
                    raise RuntimeError(f'Sensor launch exited ({child.returncode}); see {log_path}')
                time.sleep(.2)
        except KeyboardInterrupt: pass
        finally:
            stop('sensors')
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill(); child.wait()
    return 0


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    raise SystemExit(main())
