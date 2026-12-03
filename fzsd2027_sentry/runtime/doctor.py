#!/usr/bin/env python3
"""Inspect imports, local assets and ROS prefixes without starting any controller."""
import argparse
import importlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT),str(ROOT/'app')]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--python-only',action='store_true')
    parser.add_argument('--simulation',action='store_true')
    parser.add_argument('--hardware',action='store_true')
    parser.add_argument('--output')
    args=parser.parse_args()
    report={'root':str(ROOT),'passed':False,'python':{},'ros_prefixes':{},'errors':[]}
    for name in ['numpy','scipy','torch','cvxpy','cvxpylayers','gctl','yaml','flask','PIL','neupan']:
        try:
            module=importlib.import_module(name)
            report['python'][name]=str(getattr(module,'__file__','built-in'))
        except (ImportError,OSError) as error:
            report['errors'].append(f'{name}: {error}')
    if 'neupan' in report['python'] and not Path(report['python']['neupan']).is_relative_to(ROOT):
        report['errors'].append('NeuPAN was imported from outside this folder')
    checkpoint=ROOT/'app/model/fzsd2026_sentry_3d/model_2000.pth'
    if not checkpoint.is_file():
        report['errors'].append('Missing trained DUNE checkpoint')
    if not args.python_only:
        try:
            from ament_index_python.packages import get_package_prefix
            import rclpy
            import rmoss_interfaces
            packages=['rmoss_interfaces']+(['rmu_gazebo_simulator','rmoss_gz_plugins','fzsd2026_robot_description'] if args.simulation else [])
            if args.hardware:
                from fzsd_rm_interfaces.msg import RobotStateInfo, Models
                from livox_ros_driver2.msg import CustomMsg
                from vision_interfaces.msg import AutoAim, Robot
                import fzsd_sentry_hardware
                packages += ['fzsd_rm_interfaces','vision_interfaces','livox_ros_driver2','point_lio','fzsd_sentry_hardware']
            for package in packages:
                prefix=Path(get_package_prefix(package)).resolve()
                report['ros_prefixes'][package]=str(prefix)
                if not prefix.is_relative_to(ROOT):
                    report['errors'].append(f'{package} is not built inside this folder')
        except (ImportError,LookupError) as error:
            report['errors'].append(f'ROS: {error}')
    report['passed']=not report['errors']
    if args.output:
        path=Path(args.output);path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())

