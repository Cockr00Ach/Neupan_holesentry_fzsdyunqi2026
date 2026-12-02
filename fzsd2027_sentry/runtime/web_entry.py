#!/usr/bin/env python3
"""Standalone UI uses the same domain and cancel contract as its selected profile."""
import argparse
import os
from pathlib import Path
import sys
import yaml

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(add_help=False)
parser.add_argument('--robot',action='store_true')
args,remaining=parser.parse_known_args()
os.environ.setdefault('ROS_DOMAIN_ID','0' if args.robot else '42')
command=[sys.executable,str(root/'app/web/web_server.py'),*remaining]
if args.robot:
    params=yaml.safe_load((root/'config/robot.yaml').read_text())['/**']['ros__parameters']
    ns=params.get('robot_ns','red_standard_robot1').strip('/')
    command+=['--ros-args','-r','/neupan_cancel:=/fzsd2027_sentry/cancel',
              '-r',f'/{ns}/chassis_odometry_gt:='+params['odom_topic'],'-p','use_sim_time:=false']
os.execvpe(command[0],command,os.environ)
