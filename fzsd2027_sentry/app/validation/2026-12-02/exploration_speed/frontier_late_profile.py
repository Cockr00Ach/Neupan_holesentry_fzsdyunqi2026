"""Offline-only profile of the saved late exploration map. No ROS imports or I/O."""
import cProfile
import hashlib
import io
import json
from pathlib import Path
import pstats
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(HERE))
from autonomous_mapper import FrontierPlanner

OUT = Path(__file__).with_suffix('')
MAP = HERE/'validation/2026-12-02/exploration_optimized_v1.map.npz'
POSE = (17.634862801264436, 13.28929620012946)


class AuditPlanner(FrontierPlanner):
    def __init__(self, profile_astar=False):
        super().__init__()
        self.astar_audit = []
        self.line_calls = 0
        self.line_seconds = 0.
        self.profile_astar = profile_astar

    def _astar(self, start, goal):
        profile = cProfile.Profile() if self.profile_astar else None
        began = time.perf_counter()
        if profile:
            profile.enable()
        result = super()._astar(start,goal)
        if profile:
            profile.disable()
        record = {'start':[int(v) for v in start],'goal':[int(v) for v in goal],'wall_seconds':time.perf_counter()-began,
                  'cells':None if result is None else len(result),'reason':self.last_reason}
        if profile:
            stats = pstats.Stats(profile)
            record['closed_expansions'] = sum(v[0] for k,v in stats.stats.items()
                if "'add' of 'set'" in k[2])
            record['budget_reached'] = record['closed_expansions'] >= self.config.max_expansions
            stream = io.StringIO()
            pstats.Stats(profile,stream=stream).sort_stats('cumulative').print_stats(12)
            record['profile'] = stream.getvalue()
        self.astar_audit.append(record)
        print(json.dumps({'astar':record['goal'],'seconds':record['wall_seconds'],
                          'cells':record['cells'],'reason':record['reason'],
                          'expanded':record.get('closed_expansions')}),flush=True)
        return result

    def _line_clear(self, *args, **kwargs):
        self.line_calls += 1
        began = time.perf_counter()
        result = super()._line_clear(*args,**kwargs)
        self.line_seconds += time.perf_counter()-began
        return result


def run(profile_astar=False):
    data = np.load(MAP)
    planner = AuditPlanner(profile_astar)
    planner.update_map(data['data'],float(data['resolution']),tuple(data['origin']))
    began = time.perf_counter()
    result = planner.select_frontier(POSE)
    return {'profiled_astar':profile_astar,'total_wall_seconds':time.perf_counter()-began,
            'reason':planner.last_reason,'line_calls':planner.line_calls,
            'line_wall_seconds':planner.line_seconds,'astar_calls':planner.searches,
            'astar':planner.astar_audit,'selected':None if result is None else {
                'goal':result.goal,'length':result.length,'gain':result.information_gain,
                'path':result.path}}


if __name__ == '__main__':
    report = {'scope':'Read-only offline captured map. No simulations or ROS nodes started.',
              'source_sha256':hashlib.sha256((HERE/'autonomous_mapper.py').read_bytes()).hexdigest(),
              'map':str(MAP),'pose':POSE}
    report['production_timing'] = run()
    OUT.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'production_timing':report['production_timing']['total_wall_seconds'],
                      'astar_calls':report['production_timing']['astar_calls'],
                      'line_calls':report['production_timing']['line_calls']}),flush=True)
    report['profiled_expansions'] = run(True)
    OUT.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
