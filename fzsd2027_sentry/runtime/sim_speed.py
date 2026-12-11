"""Generate a simulation-only planner with matching reference and speed limits."""
import argparse
import math
from pathlib import Path
import yaml


def configure(source, output, speed):
    if not math.isfinite(speed) or not .1<=speed<=2.5:
        raise ValueError('simulation speed must be within .1..2.5 m/s')
    source,output=Path(source).resolve(),Path(output)
    data=yaml.safe_load(source.read_text())
    if data['robot'].get('omni_control')!='cartesian':
        raise ValueError('simulation speed override requires Cartesian omni control')
    acceleration=min(2.5,max(1.2,1.4*speed))
    data['ref_speed']=speed
    data['robot']['max_speed']=[speed,speed]
    data['robot']['max_acce']=[acceleration,acceleration]
    checkpoint=Path(data['pan']['dune_checkpoint'])
    if not checkpoint.is_absolute():checkpoint=(source.parent/checkpoint).resolve()
    data['pan']['dune_checkpoint']=str(checkpoint)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(yaml.safe_dump(data,sort_keys=False))
    return acceleration


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--speed',type=float,required=True);args=parser.parse_args()
    print(configure(args.source,args.output,args.speed))
