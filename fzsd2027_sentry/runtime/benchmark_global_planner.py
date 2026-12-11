#!/usr/bin/env python3
"""Offline wall-clock planning comparison on the same saved PGM."""
import argparse,hashlib,importlib.util,json,platform,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]


def measure(source,map_path,preferred):
    spec=importlib.util.spec_from_file_location('measured_global_planner',source)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    planner=module.GlobalPlanner(str(map_path),.3,.35,preferred_clearance=preferred)
    results=[]
    for start,goal in [((-15.,0.),(15.,0.)),((15.,0.),(-15.,11.)),((-15.,11.),(15.,-11.))]:
        begin=time.perf_counter();path=planner.plan(start,goal);elapsed=time.perf_counter()-begin
        results.append({'start':start,'goal':goal,'seconds':elapsed,'found':bool(path),
                        'length':None if not path else float(np.linalg.norm(np.diff(np.asarray(path)[:,:2],axis=0),axis=1).sum())})
    return {'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'preferred_clearance':preferred,'results':results}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline-source',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();map_path=ROOT/'app/map/big_arena.yaml'
    report={'hardware':platform.processor(),'map':str(map_path),'map_dimensions':[800,600],
            'same_hard_inflation_radius':.3,
            'baseline_profile':measure(a.baseline_source,map_path,1.),
            'updated_profile':measure(ROOT/'app/global_planner.py',map_path,.55),
            'limitations':'Different comfort objectives, same hard radius and goals. Offline compute time, not end-to-end ROS response or real vehicle validation.'}
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
