"""Offline-only acceleration experiments, preserving the saved navigation mask."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

HERE = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(HERE))
from autonomous_mapper import FrontierPlanner

MAP = HERE/'validation/2026-12-02/exploration_optimized_v1.map.npz'
POSE = (17.634862801264436,13.28929620012946)


class ScalarDDA(FrontierPlanner):
    def _line_clear(self,a,b,mask=None):
        begin,end=self._grid_float(a),self._grid_float(b)
        mask=self.navigation if mask is None else mask
        x,y=math.floor(begin[0]),math.floor(begin[1])
        tx,ty=math.floor(end[0]),math.floor(end[1])
        dx,dy=float(end[0]-begin[0]),float(end[1]-begin[1])
        sx,sy=(1 if dx>0 else -1 if dx<0 else 0),(1 if dy>0 else -1 if dy<0 else 0)
        cx=(((x+(sx>0))-begin[0])/dx) if abs(dx)>1e-12 else math.inf
        cy=(((y+(sy>0))-begin[1])/dy) if abs(dy)>1e-12 else math.inf
        vx,vy=(abs(1./dx) if abs(dx)>1e-12 else math.inf),(abs(1./dy) if abs(dy)>1e-12 else math.inf)
        def good(i,j):
            return 0<=i<self.width and 0<=j<self.height and bool(mask[j,i])
        for _ in range(self.width+self.height+4):
            if not good(x,y):return False
            if x==tx and y==ty:return True
            if min(cx,cy)>=1.-1e-10:
                if not good(tx,ty):return False
                ex,ey=cx<=1.+1e-10,cy<=1.+1e-10
                if ex and not good(x+sx,y):return False
                if ey and not good(x,y+sy):return False
                if ex and ey and not good(x+sx,y+sy):return False
                return True
            if abs(cx-cy)<1e-10:
                if not good(x+sx,y) or not good(x,y+sy):return False
                x+=sx;y+=sy;cx+=vx;cy+=vy
            elif cx<cy:
                x+=sx;cx+=vx
            else:
                y+=sy;cy+=vy
        return False


class SingleSource(FrontierPlanner):
    def __init__(self):
        super().__init__()
        self.tree_key=None
        self.tree_build_seconds=self.tree_search_seconds=0.

    def _astar(self,start,goal):
        self.searches+=1
        key=(self.version,start)
        if key!=self.tree_key:
            began=time.perf_counter()
            nav=self.navigation
            flat=np.flatnonzero(nav)
            index=np.full(nav.shape,-1,dtype=np.int32)
            index.ravel()[flat]=np.arange(flat.size,dtype=np.int32)
            rows,cols,weights=[],[],[]
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                x0,x1=max(0,-dx),min(self.width,self.width-dx)
                y0,y1=max(0,-dy),min(self.height,self.height-dy)
                mask=nav[y0:y1,x0:x1]&nav[y0+dy:y1+dy,x0+dx:x1+dx]
                if dx and dy:
                    mask &= nav[y0:y1,x0+dx:x1+dx]&nav[y0+dy:y1+dy,x0:x1]
                src=index[y0:y1,x0:x1][mask]
                dst=index[y0+dy:y1+dy,x0+dx:x1+dx][mask]
                clearance=self.clearance[y0+dy:y1+dy,x0+dx:x1+dx][mask]
                cost=math.hypot(dx,dy)*(1.+.5*np.maximum(0.,.9-clearance)**2)
                rows.append(src);cols.append(dst);weights.append(cost)
            graph=coo_matrix((np.concatenate(weights),(np.concatenate(rows),np.concatenate(cols))),shape=(flat.size,flat.size)).tocsr()
            self.tree_build_seconds+=time.perf_counter()-began
            began=time.perf_counter()
            distances,previous=dijkstra(graph,directed=True,indices=int(index[start[1],start[0]]),return_predecessors=True)
            self.tree_search_seconds+=time.perf_counter()-began
            self.tree_key=key;self.node_index=index;self.node_flat=flat
            self.distances,self.previous=distances,previous
            self.graph_nodes,self.graph_edges=graph.shape[0],graph.nnz
        node=int(self.node_index[goal[1],goal[0]])
        if node<0 or not math.isfinite(self.distances[node]):return None
        path=[]
        while node>=0:
            cell=int(self.node_flat[node]);path.append((cell%self.width,cell//self.width))
            node=int(self.previous[node])
        return path[::-1]


class Combined(ScalarDDA,SingleSource):
    pass


def dda_equivalence():
    rng=np.random.default_rng(20261202)
    p,q=FrontierPlanner(),ScalarDDA()
    grid=np.zeros((50,70),dtype=np.int16)
    grid[rng.random(grid.shape)<.10]=100
    for planner in (p,q):
        planner.update_map(grid,.1,(-2.,-1.,.13))
        planner._prepare((1.05,1.05))
    # Directly compare arbitrary masks: no valid-start assumption is needed.
    for _ in range(10000):
        a,b=rng.uniform([-2.,-1.],[5.,4.],size=(2,2))
        if rng.random()<.2:a=np.round(a,1)
        if rng.random()<.2:b=np.round(b,1)
        assert p._line_clear(a,b,p.navigation)==q._line_clear(a,b,q.navigation),(a,b)
    return 10000


def run(cls):
    snapshot=np.load(MAP)
    planner=cls()
    planner.update_map(snapshot['data'],float(snapshot['resolution']),tuple(snapshot['origin']))
    began=time.perf_counter();plan=planner.select_frontier(POSE);elapsed=time.perf_counter()-began
    return {'class':cls.__name__,'wall_seconds':elapsed,'reason':planner.last_reason,
            'selected':None if plan is None else {'goal':plan.goal,'length':plan.length,'gain':plan.information_gain,
                'all_segments_original_validator_safe':all(FrontierPlanner._line_clear(planner,a,b) for a,b in zip(plan.path[:-1],plan.path[1:]))},
            'graph_nodes':getattr(planner,'graph_nodes',None),'graph_edges':getattr(planner,'graph_edges',None),
            'tree_build_seconds':getattr(planner,'tree_build_seconds',None),
            'tree_search_seconds':getattr(planner,'tree_search_seconds',None)}


if __name__=='__main__':
    result={'scope':'Offline experimental subclasses only; production source unchanged.',
            'dda_equivalence_random_masks':dda_equivalence(),'runs':[]}
    for cls in (ScalarDDA,SingleSource,Combined):
        record=run(cls);result['runs'].append(record);print(json.dumps(record),flush=True)
        Path(__file__).with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n')
