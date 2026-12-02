#!/usr/bin/env python3
"""Online frontier exploration that delegates every motion to the NeuPAN bridge.

Only OccupancyGrid and odometry are used; no saved PGM, world model or chassis
command interface is read.  The pure planner/state machine can be imported and
tested without ROS.  Start with ``python3 autonomous_mapper.py --auto`` after
starting the online mapper and a waiting bridge configured for mapping speed.
"""
import argparse
from dataclasses import dataclass, fields
import heapq
import json
import math

import numpy as np
from scipy import ndimage


@dataclass
class ExplorerConfig:
    inflation_radius: float = .55
    goal_clearance: float = .65
    frontier_standoff: float = .45
    sparse_standoff: float = .25
    gap_closing_radius: float = .12
    unknown_core_radius: float = .15
    unknown_min_region_area: float = .20
    information_radius: float = 3.5
    min_goal_distance: float = 1.0
    frontier_min_cells: int = 4
    candidate_count: int = 8
    candidate_sectors: int = 6
    candidate_spacing: float = 1.2
    preferred_goal_distance: float = 3.0
    visibility_rays: int = 144
    free_threshold: int = 25
    occupied_threshold: int = 65
    gain_weight: float = 2.0
    distance_weight: float = .55
    clearance_weight: float = .30
    goal_tolerance: float = .40
    goal_timeout: float = 75.0
    progress_timeout: float = 15.0
    progress_distance: float = .30
    blacklist_duration: float = 60.0
    blacklist_radius: float = 1.0
    max_goal_replans: int = 2
    max_failures: int = 8
    finish_confirmations: int = 3
    max_expansions: int = 120000
    odom_timeout: float = 2.0
    map_timeout: float = 8.0
    minimum_information_gain: float = .10
    observation_wait: float = 2.0
    footprint_seed_radius: float = .20
    mapping_reference_speed: float = 1.0
    probe_speed: float = .30
    probe_min_distance: float = 1.0
    probe_max_distance: float = 1.3
    probe_obstacle_clearance: float = .75
    probe_support_radius: float = .15
    probe_support_fraction: float = .20
    probe_support_min_cells: int = 6
    probe_support_span: float = .20
    probe_timeout: float = 10.0
    probe_progress_timeout: float = 4.0
    probe_distance_budget: float = 1.4
    probe_arming_timeout: float = 3.0
    nearfield_wait_timeout: float = 15.0
    safe_space_wait_timeout: float = 15.0
    selection_period: float = .25
    handoff_enabled: bool = True
    handoff_interval: float = 1.0
    handoff_remaining: float = 1.2
    handoff_min_duration: float = 1.0
    handoff_min_speed: float = .20
    handoff_min_route_length: float = 2.0
    handoff_goal_separation: float = 1.5


@dataclass
class ExplorationPlan:
    goal: tuple
    path: list
    information_gain: float
    length: float
    map_version: int
    probe: bool = False


@dataclass
class ExplorerAction:
    path: list | None = None
    cancel: bool = False
    save: bool = False
    parameters: dict | None = None
    restore_speed: bool = False


def disk(cells):
    cells = max(0, int(cells))
    y, x = np.mgrid[-cells:cells+1, -cells:cells+1]
    return x*x+y*y <= cells*cells


def route_position(path, robot_xy):
    """Closest segment and remaining arc length, even on long straight legs."""
    points = np.asarray(path,dtype=float)
    delta = np.diff(points,axis=0)
    squared = np.sum(delta*delta,axis=1)
    fraction = np.clip(np.sum((np.asarray(robot_xy[:2])-points[:-1])*delta,axis=1)
                       / np.maximum(squared,1e-12),0.,1.)
    projected = points[:-1]+fraction[:,None]*delta
    cross = np.linalg.norm(projected-np.asarray(robot_xy[:2]),axis=1)
    index = int(np.argmin(cross))
    lengths = np.sqrt(squared)
    remaining = float(cross[index]+(1.-fraction[index])*lengths[index]+lengths[index+1:].sum())
    return index,remaining


class FrontierPlanner:
    """A cumulative online grid, conservative connectivity and safe full routes.

    Arrays follow OccupancyGrid ordering: row zero has the smallest local y.
    Tiny unknown holes between observed rays may be closed; occupied cells and
    their inflation are always forbidden.  Goals themselves are observed free.
    """
    def __init__(self, config=None):
        self.config = config or ExplorerConfig()
        self.data = None
        self.version = 0
        self.last_reason = 'waiting_for_map'
        self._cache_key = None
        self._routing_batch = None
        self.searches = 0
        self.known_area = 0.
        self.known_fraction = 0.
        self.observed = None

    def update_map(self, data, resolution, origin=(0., 0., 0.)):
        array = np.asarray(data, dtype=np.int16)
        if array.ndim != 2 or not array.size or resolution <= 0:
            raise ValueError('map must be a nonempty 2-D grid with positive resolution')
        origin = tuple(float(v) for v in origin)
        if len(origin) == 2:
            origin += (0.,)
        if len(origin) != 3 or not np.isfinite([resolution, *origin]).all():
            raise ValueError('invalid map geometry')
        same_geometry = (self.data is not None and self.data.shape == array.shape
                         and self.resolution == float(resolution) and self.origin == origin)
        unchanged = same_geometry and np.array_equal(self.data, array)
        if unchanged:
            return False
        self.data = array.copy()
        self._routing_batch = None
        self.resolution, self.origin = float(resolution), origin
        self.height, self.width = array.shape
        self.version += 1
        self._cache_key = None
        observed = array >= 0
        if not same_geometry or not np.any(observed):
            self.observed = observed.copy()
        else:
            self.observed |= observed
        known = int(np.count_nonzero(array >= 0))
        self.known_area = known * self.resolution**2
        self.known_fraction = known / array.size
        return True

    def reset(self):
        """Invalidate knowledge explicitly, even when the next map is nonempty."""
        self.data = self.observed = None
        self.version += 1
        self._cache_key = None
        self.known_area = self.known_fraction = 0.
        self._routing_batch = None

    def _grid_float(self, xy):
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        x, y = np.asarray(xy, dtype=float)[:2] - self.origin[:2]
        return np.array([c*x+s*y, -s*x+c*y]) / self.resolution

    def world_to_cell(self, xy):
        return tuple(np.floor(self._grid_float(xy)).astype(int))

    def cell_to_world(self, cell):
        x, y = (np.asarray(cell, dtype=float)+.5) * self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return (self.origin[0]+c*x-s*y, self.origin[1]+s*x+c*y)

    def _inside(self, cell):
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def _prepare(self, robot_xy):
        if self.data is None:
            self.last_reason = 'waiting_for_map'
            return False
        start = self.world_to_cell(robot_xy)
        if not self._inside(start):
            self.last_reason = 'robot_outside_online_map'
            return False
        key = (self.version, start)
        if key == self._cache_key:
            return bool(self.navigation[start[1], start[0]])
        cfg = self.config
        free = (self.data >= 0) & (self.data <= cfg.free_threshold)
        occupied = self.data >= cfg.occupied_threshold
        unknown = ~(free | occupied)
        # A lidar has a blind disk immediately underneath its own chassis.
        # The current occupied footprint is known free from odometry, but this
        # seed never overwrites a reported occupied cell or its inflation.
        support = free.copy()
        gap = int(round(cfg.gap_closing_radius / self.resolution))
        if gap:
            support |= ndimage.binary_closing(free, structure=disk(gap)) & ~occupied
        seed_radius = min(.20, max(0., cfg.footprint_seed_radius))
        seed_cells = int(math.ceil(seed_radius/self.resolution))
        x0, x1 = max(0, start[0]-seed_cells), min(self.width, start[0]+seed_cells+1)
        y0, y1 = max(0, start[1]-seed_cells), min(self.height, start[1]+seed_cells+1)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        support[y0:y1, x0:x1] |= (((xx-start[0])**2+(yy-start[1])**2)
                                  * self.resolution**2 <= seed_radius**2) & ~occupied[y0:y1, x0:x1]
        padded = np.pad(~occupied, 1, constant_values=False)
        clearance = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution
        navigation = support & (clearance >= cfg.inflation_radius)
        self.free, self.occupied, self.unknown = free, occupied, unknown
        self.support, self.clearance, self.navigation = support, clearance, navigation
        self.known_clearance = ndimage.distance_transform_edt(np.pad(support, 1))[1:-1, 1:-1] * self.resolution
        self._cache_key = key
        if not navigation[start[1], start[0]]:
            self.last_reason = 'waiting_for_safe_free_space'
            return False
        self.labels, _ = ndimage.label(navigation)  # 4-connectivity forbids diagonal squeezing
        self.reachable = self.labels == self.labels[start[1], start[0]]
        self.last_reason = 'ready'
        return True

    def _line_clear(self, a, b, mask=None):
        """Exact supercover DDA without allocating NumPy arrays per crossed cell."""
        begin, end = self._grid_float(a), self._grid_float(b)
        mask = self.navigation if mask is None else mask
        ax,ay,bx,by = float(begin[0]),float(begin[1]),float(end[0]),float(end[1])
        if not all(math.isfinite(v) for v in (ax,ay,bx,by)):
            return False
        x,y,tx,ty = math.floor(ax),math.floor(ay),math.floor(bx),math.floor(by)
        dx,dy = bx-ax,by-ay
        sx = 1 if dx > 0. else -1 if dx < 0. else 0
        sy = 1 if dy > 0. else -1 if dy < 0. else 0
        cross_x = ((x+(1 if sx>0 else 0)-ax)/dx if abs(dx)>1e-12 else math.inf)
        cross_y = ((y+(1 if sy>0 else 0)-ay)/dy if abs(dy)>1e-12 else math.inf)
        stride_x = abs(1./dx) if abs(dx)>1e-12 else math.inf
        stride_y = abs(1./dy) if abs(dy)>1e-12 else math.inf

        def clear(cx,cy):
            return 0 <= cx < self.width and 0 <= cy < self.height and bool(mask[cy,cx])

        for _ in range(self.width+self.height+4):
            if not (0 <= x < self.width and 0 <= y < self.height and mask[y,x]):
                return False
            if x == tx and y == ty:
                return True
            if min(cross_x,cross_y) >= 1.-1e-10:
                # Include the closed endpoint and cells touched at t=1, never
                # step beyond it (especially along a negative axis).
                if not clear(tx,ty):
                    return False
                touch_x,touch_y = cross_x <= 1.+1e-10,cross_y <= 1.+1e-10
                return ((not touch_x or clear(x+sx,y))
                        and (not touch_y or clear(x,y+sy))
                        and (not (touch_x and touch_y) or clear(x+sx,y+sy)))
            if abs(cross_x-cross_y) < 1e-10:
                if not clear(x+sx,y) or not clear(x,y+sy):
                    return False
                x,y = x+sx,y+sy
                cross_x,cross_y = cross_x+stride_x,cross_y+stride_y
            elif cross_x < cross_y:
                x += sx
                cross_x += stride_x
            else:
                y += sy
                cross_y += stride_y
        return False

    def _astar(self, start, goal):
        self.searches += 1
        heap = [(math.dist(start, goal), 0., start)]
        costs, parent, closed = {start: 0.}, {}, set()
        while heap and len(closed) < self.config.max_expansions:
            _, cost, cell = heapq.heappop(heap)
            if cell in closed:
                continue
            if cell == goal:
                path = [cell]
                while cell in parent:
                    cell = parent[cell]
                    path.append(cell)
                return path[::-1]
            closed.add(cell)
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                nxt = cell[0]+dx, cell[1]+dy
                if not self._inside(nxt) or not self.navigation[nxt[1], nxt[0]]:
                    continue
                if dx and dy and (not self.navigation[cell[1], nxt[0]] or not self.navigation[nxt[1], cell[0]]):
                    continue
                clearance = self.clearance[nxt[1], nxt[0]]
                step = math.hypot(dx,dy) * (1.+.5*max(0., .9-clearance)**2)
                new_cost = cost+step
                if new_cost < costs.get(nxt, math.inf):
                    costs[nxt], parent[nxt] = new_cost, cell
                    heapq.heappush(heap, (new_cost+math.dist(nxt,goal), new_cost, nxt))
        self.last_reason = ('search_budget_exhausted' if heap
                            and len(closed) >= self.config.max_expansions else 'no_route')
        return None

    def _new_routing_batch(self, robot_xy, candidate_count):
        """Share one shortest-path tree for a large normal-budget selection.

        Small maps and explicitly restricted search budgets retain the bounded
        A* implementation. The graph never exceeds the current reachable map
        or the combined expansion allowance of these candidate searches.
        Its allocation is lazy: a batch of entirely clear lines needs no tree.
        """
        if candidate_count < 2 or self.config.max_expansions < 120000:
            return None
        count = int(np.count_nonzero(self.reachable))
        if not 20000 < count <= self.config.max_expansions*candidate_count:
            return None
        start = self.world_to_cell(robot_xy)
        return {'key':(self.version,start),'tree':None}

    def _build_routing_tree(self, start):
        """Use the same directed eight-neighbour cost and corner rules as A*."""
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import dijkstra

        active = self.reachable
        flat = np.flatnonzero(active)
        index = np.full(active.shape,-1,dtype=np.int32)
        index.ravel()[flat] = np.arange(flat.size,dtype=np.int32)
        sources,destinations,weights = [],[],[]
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            x0,x1 = max(0,-dx),min(self.width,self.width-dx)
            y0,y1 = max(0,-dy),min(self.height,self.height-dy)
            allowed = active[y0:y1,x0:x1] & active[y0+dy:y1+dy,x0+dx:x1+dx]
            if dx and dy:
                allowed &= (active[y0:y1,x0+dx:x1+dx]
                            & active[y0+dy:y1+dy,x0:x1])
            sources.append(index[y0:y1,x0:x1][allowed])
            destinations.append(index[y0+dy:y1+dy,x0+dx:x1+dx][allowed])
            clearance = self.clearance[y0+dy:y1+dy,x0+dx:x1+dx][allowed]
            weights.append(math.hypot(dx,dy)*(1.+.5*np.maximum(0.,.9-clearance)**2))
        graph = coo_matrix((np.concatenate(weights),
            (np.concatenate(sources),np.concatenate(destinations))),
            shape=(flat.size,flat.size)).tocsr()
        self.searches += 1
        distances,previous = dijkstra(graph,directed=True,
            indices=int(index[start[1],start[0]]),return_predecessors=True)
        # The adjacency and edge-building arrays die here. Retain only one
        # map-sized lookup and the predecessor/distance vectors for this batch.
        return index,flat,distances,previous

    def _batch_route_cells(self, start, goal):
        batch = self._routing_batch
        if batch['tree'] is None:
            batch['tree'] = self._build_routing_tree(start)
        index,flat,distances,previous = batch['tree']
        node = int(index[goal[1],goal[0]])
        if node < 0 or not math.isfinite(distances[node]):
            self.last_reason = 'no_route'
            return None
        path = []
        while node >= 0:
            cell = int(flat[node])
            path.append((cell%self.width,cell//self.width))
            node = int(previous[node])
        return path[::-1]

    def plan_to_goal(self, robot_xy, goal_xy, information_gain=0.):
        if not self._prepare(robot_xy):
            return None
        start, goal = self.world_to_cell(robot_xy), self.world_to_cell(goal_xy)
        if (not self._inside(goal) or not self.free[goal[1],goal[0]]
                or not self.reachable[goal[1],goal[0]]):
            self.last_reason = 'goal_not_observed_free_or_reachable'
            return None
        if self._line_clear(robot_xy,goal_xy):
            points = [tuple(robot_xy[:2]),tuple(goal_xy[:2])]
        else:
            batch = self._routing_batch
            cells = (self._batch_route_cells(start,goal)
                     if batch is not None and batch['key'] == (self.version,start)
                     else self._astar(start,goal))
            if cells is None:
                return None
            points = [tuple(robot_xy[:2])] + [self.cell_to_world(c) for c in cells[1:]]
        if len(points) < 2:
            self.last_reason = 'goal_too_close'
            return None
        points[-1] = tuple(goal_xy[:2])
        # The actual start and end can sit off the cell centre; validate joins.
        if not all(self._line_clear(a,b) for a,b in zip(points[:-1], points[1:])):
            self.last_reason = 'unsafe_path_join'
            return None
        shortened, index = [points[0]], 0
        while index < len(points)-1:
            end = len(points)-1
            while end > index+1 and not self._line_clear(points[index], points[end]):
                end -= 1
            shortened.append(points[end])
            index = end
        # Round bends only when the complete new polyline stays in safe cells.
        for _ in range(2):
            rounded = [shortened[0]]
            for a,b in zip(shortened[:-1], shortened[1:]):
                a,b = np.asarray(a),np.asarray(b)
                rounded.extend((tuple(.75*a+.25*b),tuple(.25*a+.75*b)))
            rounded.append(shortened[-1])
            if all(self._line_clear(a,b) for a,b in zip(rounded[:-1],rounded[1:])):
                shortened = rounded
            else:
                break
        length = sum(math.dist(a,b) for a,b in zip(shortened[:-1],shortened[1:]))
        self.last_reason = 'selected'
        return ExplorationPlan(tuple(goal_xy[:2]), shortened, float(information_gain), length, self.version)

    def _information_utility(self, gain, length, clearance):
        """Reward useful area per travel cost, including short-goal stop overhead.

        The former log(area) rapidly saturated and made a nearby sampling hole
        beat a much larger unobserved region. Short goals remain available, but
        an equally informative 3 m route is preferred to repeated 1 m stops.
        """
        cfg = self.config
        length = np.asarray(length)
        short_weight = np.minimum(1.,np.maximum(.35,length/max(1.,cfg.preferred_goal_distance)))
        travel_cost = 1.+max(0.,cfg.distance_weight)*length
        return (cfg.gain_weight*np.asarray(gain)*short_weight/travel_cost
                + cfg.clearance_weight*np.minimum(clearance,1.5)-.01*length)

    def _visible_unknown_gain(self, xy, unknown_region, blocking=None):
        """Estimate observable unknown area, stopping each ray at known obstacles.

        Polar samples carry their annular-sector area rather than counting ray
        hits: overlapping samples close to the sensor do not inflate the gain.
        This predicts observations only; it never makes unknown cells walkable.
        """
        cfg = self.config
        radius = max(self.resolution,float(cfg.information_radius))
        rays = max(32,int(cfg.visibility_rays))
        count = max(1,int(math.ceil(radius/(self.resolution*.5))))
        step = radius/count
        ranges = (np.arange(count)+.5)*step
        angles = np.arange(rays)*2.*math.pi/rays
        direction = np.column_stack([np.cos(angles),np.sin(angles)])
        sample = self._grid_float(xy)+direction[:,None,:]*ranges[None,:,None]/self.resolution
        cells = np.floor(sample).astype(int)
        xx,yy = cells[:,:,0],cells[:,:,1]
        inside = (xx>=0)&(xx<self.width)&(yy>=0)&(yy<self.height)
        xx,yy = np.clip(xx,0,self.width-1),np.clip(yy,0,self.height-1)
        if blocking is None:
            # One grid cell of conservative occlusion prevents a sub-cell
            # grazing sample from jumping across a thin occupied wall.
            blocking = ndimage.binary_dilation(self.occupied,structure=np.ones((3,3)))
        hidden = np.maximum.accumulate((~inside)|blocking[yy,xx],axis=1)
        visible_unknown = inside & ~hidden & unknown_region[yy,xx]
        area = ranges*step*(2.*math.pi/rays)
        return float(np.sum(visible_unknown*area[None,:]))

    def select_frontier(self, robot_xy, excluded_goals=()):
        if not self._prepare(robot_xy):
            return None
        cfg = self.config
        if not np.any(self.free):
            self.last_reason = 'waiting_for_initial_free_space'
            return None
        yy, xx = np.indices(self.data.shape)
        robot_grid = self._grid_float(robot_xy)
        distances = np.hypot(xx+.5-robot_grid[0], yy+.5-robot_grid[1])*self.resolution
        if not np.any(self.free & self.reachable
                      & (distances > min(.20,cfg.footprint_seed_radius)+.10)):
            self.last_reason = 'waiting_for_nearfield_connection'
            return None
        core_cells = max(1, int(round(cfg.unknown_core_radius/self.resolution)))
        core = ndimage.distance_transform_edt(self.unknown) * self.resolution > cfg.unknown_core_radius
        unknown_region = ndimage.binary_dilation(core, structure=disk(core_cells)) & self.unknown
        unknown_labels,unknown_count = ndimage.label(unknown_region,structure=np.ones((3,3)))
        if unknown_count:
            areas = np.bincount(unknown_labels.ravel())*self.resolution**2
            unknown_region &= areas[unknown_labels] >= max(0.,cfg.unknown_min_region_area)
        frontier = self.free & ndimage.binary_dilation(unknown_region)
        labels, count = ndimage.label(frontier, structure=np.ones((3,3)))
        sizes = np.bincount(labels.ravel())
        if count:
            frontier &= sizes[labels] >= cfg.frontier_min_cells
        if not np.any(frontier):
            self.last_reason = 'no_frontiers'
            return None
        frontier_distance,nearest_frontier = ndimage.distance_transform_edt(~frontier,return_indices=True)
        frontier_distance *= self.resolution
        candidates = None
        for standoff in (cfg.frontier_standoff, cfg.sparse_standoff):
            candidates = (self.free & self.reachable & (self.clearance >= cfg.goal_clearance)
                          & (self.known_clearance >= standoff)
                          & (frontier_distance >= standoff*.75)
                          & (frontier_distance <= standoff+.5)
                          & (distances >= cfg.min_goal_distance))
            if np.any(candidates):
                break
        if not np.any(candidates):
            if np.any(frontier & self.reachable):
                self.last_reason = 'waiting_for_frontier_clearance'
            else:
                # A frontier across unobserved ground has not been disproved.
                # Only an observed obstacle barrier proves it is inaccessible.
                possible, _ = ndimage.label(self.clearance >= cfg.inflation_radius)
                start = self.world_to_cell(robot_xy)
                component = possible == possible[start[1],start[0]]
                self.last_reason = ('waiting_for_nearfield_connection' if np.any(frontier & component)
                                    else 'no_reachable_interior_frontier')
            return None
        for xy in excluded_goals:
            cell = self.world_to_cell(xy)
            candidates &= np.hypot(xx-cell[0], yy-cell[1])*self.resolution > cfg.blacklist_radius
        if not np.any(candidates):
            self.last_reason = 'blacklisted_frontiers'
            return None
        window = 2*max(1,int(round(cfg.information_radius/self.resolution)))+1
        approximate_gain = ndimage.uniform_filter(unknown_region.astype(float),size=window,mode='constant') * (window*self.resolution)**2
        score = self._information_utility(approximate_gain,distances,self.clearance)
        rows, cols = np.nonzero(candidates)
        order = np.argsort(score[rows,cols])[::-1]
        count = max(1,int(cfg.candidate_count))
        sectors = max(1,min(count,int(cfg.candidate_sectors)))
        bearing = np.mod(np.arctan2(rows+.5-robot_grid[1],cols+.5-robot_grid[0]),2.*math.pi)
        sector = np.floor(bearing*sectors/(2.*math.pi)).astype(int)%sectors
        nearest_rows = nearest_frontier[0,rows,cols]
        nearest_cols = nearest_frontier[1,rows,cols]
        frontier_id = labels[nearest_rows,nearest_cols]
        chosen,chosen_cells,chosen_ids = [],[],set()

        def add(index):
            if len(chosen)>=count or index in chosen:
                return False
            cell = (int(cols[index]),int(rows[index]))
            if any(math.dist(cell,other)*self.resolution < max(.7,cfg.candidate_spacing)
                   for other in chosen_cells):
                return False
            chosen.append(index)
            chosen_cells.append(cell)
            chosen_ids.add(int(frontier_id[index]))
            return True

        # Represent different directions before spending the remaining A*
        # budget on individual frontiers. Six adjacent samples of one local
        # hole must not exclude a distant unexplored side from evaluation.
        sector_best = [next(int(i) for i in order if sector[i]==value)
                       for value in np.unique(sector)]
        for index in sorted(sector_best,key=lambda i:score[rows[i],cols[i]],reverse=True):
            add(index)
        for index in order:
            if len(chosen)>=count:
                break
            if int(frontier_id[index]) not in chosen_ids:
                add(int(index))
        for index in order:
            if len(chosen)>=count:
                break
            add(int(index))
        blocking = ndimage.binary_dilation(self.occupied,structure=np.ones((3,3)))
        plans,budget_exhausted = [],False
        self._routing_batch = self._new_routing_batch(robot_xy,len(chosen))
        try:
            for index in chosen:
                cell = (int(cols[index]),int(rows[index]))
                xy = self.cell_to_world(cell)
                gain = self._visible_unknown_gain(xy,unknown_region,blocking)
                plan = self.plan_to_goal(robot_xy, xy, gain)
                budget_exhausted |= plan is None and self.last_reason == 'search_budget_exhausted'
                if plan is not None:
                    rank = float(self._information_utility(plan.information_gain,plan.length,
                                                          self.clearance[cell[1],cell[0]]))
                    plans.append((rank,plan))
        finally:
            self._routing_batch = None
        if not plans:
            self.last_reason = ('search_budget_exhausted' if budget_exhausted
                                else 'unreachable_frontiers')
            return None
        self.last_reason = 'selected'
        return max(plans,key=lambda item:item[0])[1]

    def probe_path_is_clear(self, path, robot_xy):
        """Validate one bounded probe against observed obstacles, not assumed free cells."""
        if len(path) != 2 or not self._prepare(robot_xy):
            return False
        cfg = self.config
        maximum = min(1.3, max(0., cfg.probe_max_distance))
        if (math.dist(path[0],path[1]) > maximum+1e-8
                or math.dist(path[0],robot_xy[:2]) > maximum+1e-8
                or math.dist(robot_xy[:2],path[1]) > maximum+1e-8):
            return False
        cell = self.world_to_cell(path[1])
        if not self._inside(cell) or not self.free[cell[1],cell[0]]:
            return False
        mask = self.clearance >= max(.75,cfg.probe_obstacle_clearance)
        return self._line_clear(robot_xy,path[1],mask=mask)

    def select_probe(self, robot_xy, excluded_goals=()):
        """Offer one short, slow approach to real ground observations across a blind ring.

        This never changes the online map or its normal observed-free mask.
        NeuPAN still owns avoidance; the caller must enforce and acknowledge
        the temporary speed limit before publishing this exceptional reference.
        """
        if not self._prepare(robot_xy) or not np.any(self.occupied):
            return None
        cfg = self.config
        radius = max(1,int(math.ceil(cfg.probe_support_radius/self.resolution)))
        kernel = disk(radius).astype(float)
        support_count = ndimage.convolve(self.free.astype(float),kernel,mode='constant')
        minimum_cells = max(6,int(cfg.probe_support_min_cells))
        yy,xx = np.indices(self.data.shape)
        robot_grid = self._grid_float(robot_xy)
        ranges = np.hypot(xx+.5-robot_grid[0],yy+.5-robot_grid[1])*self.resolution
        candidates = (self.free & (support_count >= minimum_cells)
                      & (support_count/kernel.sum() >= max(0.,cfg.probe_support_fraction))
                      & (self.clearance >= max(.75,cfg.probe_obstacle_clearance))
                      & (ranges >= max(1.,cfg.probe_min_distance))
                      & (ranges <= min(1.3,cfg.probe_max_distance)))
        for xy in excluded_goals:
            cell = self.world_to_cell(xy)
            candidates &= np.hypot(xx-cell[0],yy-cell[1])*self.resolution > cfg.blacklist_radius
        rows,cols = np.nonzero(candidates)
        if not len(rows):
            return None
        # Prefer the shortest well-supported probe, then the more open side.
        score = -ranges[rows,cols]+.03*np.minimum(self.clearance[rows,cols],2.)
        padded_free = np.pad(self.free,radius)
        for index in np.argsort(score)[::-1]:
            row,col = int(rows[index]),int(cols[index])
            patch = padded_free[row:row+2*radius+1,col:col+2*radius+1] & kernel.astype(bool)
            labels,_ = ndimage.label(patch,structure=np.ones((3,3)))
            connected = np.argwhere(labels == labels[radius,radius])
            if len(connected) < minimum_cells:
                continue
            spans = np.linalg.norm(connected[:,None]-connected[None,:],axis=2)*self.resolution
            if np.max(spans) < max(.20,cfg.probe_support_span)-1e-9:
                continue
            goal = self.cell_to_world((int(cols[index]),int(rows[index])))
            path = [tuple(robot_xy[:2]),goal]
            if self.probe_path_is_clear(path,robot_xy):
                return ExplorationPlan(goal,path,0.,math.dist(*path),self.version,probe=True)
        return None

    def path_is_clear(self, path, robot_xy):
        if not path or not self._prepare(robot_xy):
            return False
        index,_ = route_position(path,robot_xy)
        remaining = [tuple(robot_xy[:2])] + path[min(index+1,len(path)-1):]
        return all(self._line_clear(a,b) for a,b in zip(remaining[:-1],remaining[1:]))

    def observation_snapshot(self, xy):
        """Remember only locally unknown cells, to measure actual new evidence."""
        if self.data is None:
            return None
        x,y = self.world_to_cell(xy)
        radius = max(1, int(math.ceil(self.config.information_radius/self.resolution)))
        x0,x1 = max(0,x-radius),min(self.width,x+radius+1)
        y0,y1 = max(0,y-radius),min(self.height,y+radius+1)
        yy,xx = np.mgrid[y0:y1,x0:x1]
        circle = ((xx-x)**2+(yy-y)**2)*self.resolution**2 <= self.config.information_radius**2
        unknown = ~self.observed[y0:y1,x0:x1] & circle
        geometry = (self.data.shape,self.resolution,self.origin)
        return geometry,(y0,y1,x0,x1),unknown

    def observation_gain(self, snapshot):
        if snapshot is None or self.data is None:
            return None
        geometry,bounds,unknown = snapshot
        if geometry != (self.data.shape,self.resolution,self.origin):
            return None
        y0,y1,x0,x1 = bounds
        return float(np.count_nonzero(unknown & self.observed[y0:y1,x0:x1])) * self.resolution**2


class ExplorationController:
    """Pure state machine.  Actions are paths/cancel/save, never chassis commands."""
    def __init__(self, planner=None):
        self.planner = planner or FrontierPlanner()
        self.config = self.planner.config
        self.mode, self.reason = 'idle', 'waiting_for_start'
        self.active = None
        self.pending_goal = None
        self.goals_sent = 0
        self.handoffs = 0
        self._last_handoff_attempt = -math.inf
        self._motion_pose = self._motion_time = None
        self._motion_direction = self._motion_direction_at = None
        self.blacklist = []
        self.failures = 0
        self.replans = 0
        self.no_frontier_count = 0
        self._last_frontier_exhaustion_vote = -math.inf
        self.search_budget_failures = 0
        self.no_information_goals = []
        self.active_observation = None
        self.arrival_seen_at = self.no_information_since = None
        self.last_information_gain = 0.
        self.started_at = self.progress_at = 0.
        self.best_remaining = math.inf
        self.probe_used = False
        self.probe_stage = None
        self.probe_last_pose = None
        self.probe_travelled = 0.
        self._probe_restore = None
        self._nearfield_wait_since = None
        self._safe_space_wait_since = None

    def _restore_probe_speed(self):
        parameters,self._probe_restore = self._probe_restore,None
        self.probe_stage = None
        return parameters

    def reset_map(self, now):
        """A reset is explicit; the first replacement map may already be nonempty."""
        parameters = self._restore_probe_speed()
        self.planner.reset()
        self.active = self.pending_goal = self.active_observation = None
        self.blacklist.clear()
        self.no_information_goals.clear()
        self.failures = self.replans = self.no_frontier_count = self.search_budget_failures = 0
        self.goals_sent = 0
        self.handoffs = 0
        self._last_handoff_attempt = -math.inf
        self._motion_pose = self._motion_time = None
        self._motion_direction = self._motion_direction_at = None
        self.probe_used = False
        self._nearfield_wait_since = None
        self._safe_space_wait_since = None
        self.arrival_seen_at = self.no_information_since = None
        self.last_information_gain = 0.
        self.reason = ('waiting_for_map_after_reset' if self.mode == 'exploring'
                       else 'map_reset_waiting_for_start')
        return ExplorerAction(cancel=True,parameters=parameters,restore_speed=parameters is not None)

    def control(self, command, now):
        if command == 'start':
            if self.mode == 'exploring':
                return ExplorerAction()
            self.mode, self.reason = 'exploring', 'waiting_for_map_and_odometry'
            self.active = self.pending_goal = None
            self.failures = self.replans = self.no_frontier_count = 0
            self.search_budget_failures = 0
            self.active_observation = None
            self.arrival_seen_at = self.no_information_since = None
            self._nearfield_wait_since = None
            self._safe_space_wait_since = None
            self._last_handoff_attempt = -math.inf
            self._motion_pose = self._motion_time = None
            self._motion_direction = self._motion_direction_at = None
            return ExplorerAction()
        if command in ('pause','stop','manual'):
            self.mode = 'idle' if command == 'stop' else 'paused'
            self.reason = {'pause':'paused_by_user','stop':'stopped_by_user','manual':'manual_override'}[command]
            self.active = self.pending_goal = None
            self.active_observation = None
            self.arrival_seen_at = self.no_information_since = None
            self._nearfield_wait_since = None
            self._safe_space_wait_since = None
            self._motion_pose = self._motion_time = None
            self._motion_direction = self._motion_direction_at = None
            parameters = self._restore_probe_speed()
            return ExplorerAction(cancel=command != 'manual',save=command == 'stop',
                                  parameters=parameters,restore_speed=parameters is not None)
        self.reason = 'unknown_control_command'
        return ExplorerAction()

    def _accept(self, plan, now, bridge_status=None):
        self._nearfield_wait_since = None
        self._safe_space_wait_since = None
        replanning_same_goal = (self.pending_goal is not None
                                and math.dist(self.pending_goal,plan.goal) < .1)
        if not replanning_same_goal or self.active_observation is None:
            self.active_observation = self.planner.observation_snapshot(plan.goal)
        self.active = plan
        self.pending_goal = None
        self.started_at = self.progress_at = now
        self.best_remaining = plan.length
        self.goals_sent += 1
        self.no_frontier_count = 0
        self.search_budget_failures = 0
        self.arrival_seen_at = self.no_information_since = None
        self.reason = 'following_frontier_route'
        if plan.probe:
            bridge_status = bridge_status or {}
            live = bridge_status.get('live') or {}
            self._probe_restore = {
                'ref_speed':float(bridge_status.get('ref_speed_default',self.config.mapping_reference_speed)),
                'max_linear':float(live.get('max_linear',1.)),
                'min_ref_speed':float(live.get('min_ref_speed',.6)),
            }
            speed = min(.30,max(.1,self.config.probe_speed))
            self.probe_used,self.probe_stage = True,'arming'
            self.probe_last_pose,self.probe_travelled = tuple(plan.path[0]),0.
            self.reason = 'waiting_for_probe_speed_limit'
            return ExplorerAction(cancel=True,parameters={
                'ref_speed':speed,'max_linear':speed,'min_ref_speed':min(.1,speed)})
        return ExplorerAction(path=plan.path)

    def _reject(self, now, reason):
        self._safe_space_wait_since = None
        was_probe = self.active is not None and self.active.probe
        parameters = self._restore_probe_speed()
        if was_probe:
            self._nearfield_wait_since = now
        goal = self.active.goal if self.active is not None else self.pending_goal
        if goal is not None:
            self.blacklist.append((goal,now+self.config.blacklist_duration))
        self.failures += 1
        self.active = self.pending_goal = None
        self.active_observation = None
        self.arrival_seen_at = None
        self.reason = reason
        if self.failures >= self.config.max_failures:
            self.mode, self.reason = 'failed', 'repeated_unreachable_or_stalled_frontiers'
        return ExplorerAction(cancel=True,parameters=parameters,restore_speed=parameters is not None)

    def _observe_motion(self, robot_xy, now):
        """Keep a recent world direction from actual odometry, not chassis yaw."""
        position = np.asarray(robot_xy[:2], dtype=float)
        if self._motion_pose is not None and now > self._motion_time:
            delta = position-self._motion_pose
            length = float(np.linalg.norm(delta))
            if length >= .02:
                self._motion_direction = delta/length
                self._motion_direction_at = now
        elif self._motion_time is not None and now <= self._motion_time:
            self._motion_direction = self._motion_direction_at = None
        self._motion_pose, self._motion_time = position,now

    def _try_handoff(self, robot_xy, bridge_status, now, remaining):
        """Replace a productive, safe route without asking the chassis to stop.

        This is optional: a missing/unsafe/reversing next route leaves the current
        goal and its normal braking untouched. Probes never enter this method.
        """
        cfg, old = self.config,self.active
        reported = bridge_status.get('goal')
        speed = bridge_status.get('measured_speed',0.)
        if not isinstance(speed,(int,float)) or not math.isfinite(speed):
            return None
        if (not cfg.handoff_enabled or old is None or old.probe
                or remaining > min(1.2,max(0.,cfg.handoff_remaining))
                or now-self.started_at < max(1.,cfg.handoff_min_duration)
                or now-self._last_handoff_attempt < max(1.,cfg.handoff_interval)
                or bridge_status.get('mode') != 'driving' or reported is None
                or math.dist(reported[:2],old.goal) >= .3
                or speed <= max(.2,cfg.handoff_min_speed)
                or self._motion_direction_at is None
                or now-self._motion_direction_at > .75):
            return None
        gain = self.planner.observation_gain(self.active_observation)
        if gain is None or gain < cfg.minimum_information_gain:
            return None
        self._last_handoff_attempt = now
        excluded = ([xy for xy,_ in self.blacklist]
                    + [xy for xy,_,_ in self.no_information_goals] + [old.goal])
        previous_reason = self.planner.last_reason
        candidate = self.planner.select_frontier(robot_xy,excluded)
        if (candidate is None or candidate.probe or len(candidate.path) < 2
                or candidate.length < max(2.,cfg.handoff_min_route_length)
                or math.dist(candidate.goal,old.goal) < max(1.5,cfg.handoff_goal_separation)
                or not self.planner.path_is_clear(candidate.path,robot_xy)):
            self.planner.last_reason = previous_reason
            return None
        direction = None
        for a,b in zip(candidate.path[:-1],candidate.path[1:]):
            delta = np.asarray(b)-np.asarray(a)
            length = float(np.linalg.norm(delta))
            if length > 1e-5:
                direction = delta/length
                break
        if direction is None or float(np.dot(direction,self._motion_direction)) < 0.:
            self.planner.last_reason = previous_reason
            return None
        self.last_information_gain = float(gain)
        self.handoffs += 1
        self.replans = self.failures = 0
        action = self._accept(candidate,now)
        self.reason = 'frontier_handoff'
        return action

    def _tick_probe(self, robot_xy, bridge_status, now):
        plan,cfg = self.active,self.config
        if not self.planner.probe_path_is_clear(plan.path,robot_xy):
            return self._reject(now,'nearfield_probe_observation_changed')
        if self.probe_stage == 'arming':
            live = bridge_status.get('live') or {}
            speed = min(.30,max(.1,cfg.probe_speed))
            try:
                acknowledged = (float(bridge_status.get('ref_speed',math.inf)) <= speed+1e-4
                                and float(live.get('max_linear',math.inf)) <= speed+1e-4
                                and float(live.get('min_ref_speed',math.inf)) <= speed+1e-4
                                and float(bridge_status.get('measured_speed',math.inf)) < .12)
            except (TypeError,ValueError):
                acknowledged = False
            if acknowledged:
                self.probe_stage,self.reason = 'moving','probing_nearfield'
                self.started_at = self.progress_at = now
                self.probe_last_pose = tuple(robot_xy[:2])
                self.best_remaining = math.dist(robot_xy[:2],plan.goal)
                return ExplorerAction(path=plan.path)
            if now-self.started_at > cfg.probe_arming_timeout:
                return self._reject(now,'nearfield_probe_speed_limit_unconfirmed')
            # Volatile DDS discovery can drop the initial request. Keep the
            # robot cancelled and retry, but never publish motion before ack.
            return ExplorerAction(cancel=True,parameters={
                'ref_speed':speed,'max_linear':speed,'min_ref_speed':min(.1,speed)})
        self.probe_travelled += math.dist(robot_xy[:2],self.probe_last_pose)
        self.probe_last_pose = tuple(robot_xy[:2])
        remaining = math.dist(robot_xy[:2],plan.goal)
        matching = (bridge_status.get('goal') is not None
                    and math.dist(bridge_status['goal'][:2],plan.goal)<.3)
        if ((matching and bridge_status.get('mode')=='arrived')
                or (remaining<min(.4,cfg.goal_tolerance)
                    and bridge_status.get('measured_speed',1.)<.12)):
            self.last_information_gain = self.planner.observation_gain(self.active_observation) or 0.
            parameters = self._restore_probe_speed()
            self.active = self.active_observation = None
            self._nearfield_wait_since = now
            self.reason = 'nearfield_probe_finished_waiting_for_observations'
            return ExplorerAction(cancel=True,parameters=parameters,restore_speed=True)
        if remaining < self.best_remaining-cfg.progress_distance:
            self.best_remaining,self.progress_at = remaining,now
        if (now-self.started_at > min(10.,cfg.probe_timeout)
                or now-self.progress_at > min(4.,cfg.probe_progress_timeout)
                or self.probe_travelled > min(1.4,cfg.probe_distance_budget)
                or bridge_status.get('measured_speed',0.) > .35
                or (matching and bridge_status.get('mode')=='failed')):
            return self._reject(now,'nearfield_probe_stopped_without_progress')
        return ExplorerAction()

    def tick(self, robot_xy, bridge_status, now):
        if self.mode != 'exploring':
            return ExplorerAction()
        if robot_xy is None or self.planner.data is None:
            self.reason = 'waiting_for_map_and_odometry'
            return ExplorerAction()
        self._observe_motion(robot_xy,now)
        if self.planner.known_area <= 0.:
            self._safe_space_wait_since = None
            self.no_frontier_count = 0
            self.reason = 'waiting_for_initial_observations'
            was_driving = self.active is not None or self.pending_goal is not None
            self.active = self.pending_goal = None
            self.active_observation = None
            self.no_information_goals.clear()
            self.arrival_seen_at = self.no_information_since = None
            parameters = self._restore_probe_speed()
            return ExplorerAction(cancel=was_driving,parameters=parameters,
                                  restore_speed=parameters is not None)
        self.blacklist = [(xy,expiry) for xy,expiry in self.blacklist if expiry > now]
        cooled = []
        for xy,expiry,observation in self.no_information_goals:
            gain = self.planner.observation_gain(observation)
            if (expiry > now and gain is not None
                    and gain < self.config.minimum_information_gain):
                cooled.append((xy,expiry,observation))
        self.no_information_goals = cooled
        if self.active is not None:
            if self.active.probe:
                return self._tick_probe(robot_xy,bridge_status,now)
            cfg, plan = self.config, self.active
            distance = math.dist(robot_xy[:2],plan.goal)
            reported_goal = bridge_status.get('goal')
            matching = reported_goal is not None and math.dist(reported_goal[:2],plan.goal) < .3
            if ((matching and bridge_status.get('mode') == 'arrived')
                    or (distance < cfg.goal_tolerance and bridge_status.get('measured_speed',1.) < .12)):
                gain = self.planner.observation_gain(self.active_observation)
                if gain is None:
                    self.active_observation = self.planner.observation_snapshot(plan.goal)
                    gain = 0.
                self.last_information_gain = gain
                if gain < cfg.minimum_information_gain:
                    if self.arrival_seen_at is None:
                        self.arrival_seen_at = now
                    if now-self.arrival_seen_at < cfg.observation_wait:
                        self.reason = 'waiting_for_frontier_observation'
                        return ExplorerAction()
                    self.no_information_goals.append((plan.goal,now+cfg.blacklist_duration,
                                                       self.planner.observation_snapshot(plan.goal)))
                self.active = None
                self.active_observation = None
                self.arrival_seen_at = None
                self.replans = self.failures = 0
                self.reason = ('frontier_reached' if gain >= cfg.minimum_information_gain
                               else 'frontier_reached_without_information_gain')
                if gain >= cfg.minimum_information_gain:
                    return self._select_next(robot_xy,bridge_status,now)
                return ExplorerAction()
            if now-self.started_at > cfg.goal_timeout:
                return self._reject(now,'frontier_timeout_blacklisted')
            if matching and bridge_status.get('mode') == 'failed' and now-self.started_at > 1.5:
                return self._reject(now,'bridge_failed_frontier_blacklisted')
            _,remaining = route_position(plan.path,robot_xy)
            if remaining < self.best_remaining-cfg.progress_distance:
                self.best_remaining, self.progress_at = remaining, now
            blocked = not self.planner.path_is_clear(plan.path,robot_xy)
            stalled = now-self.progress_at > cfg.progress_timeout
            if blocked or stalled:
                if self.replans >= cfg.max_goal_replans:
                    return self._reject(now,'frontier_replan_limit_blacklisted')
                self.replans += 1
                self.pending_goal, self.active = plan.goal, None
                self.reason = 'route_blocked_replanning' if blocked else 'insufficient_progress_replanning'
                return ExplorerAction(cancel=True)
            handoff = self._try_handoff(robot_xy,bridge_status,now,remaining)
            if handoff is not None:
                return handoff
            return ExplorerAction()
        return self._select_next(robot_xy,bridge_status,now)

    def _select_next(self, robot_xy, bridge_status, now):
        if self.pending_goal is not None:
            plan = self.planner.plan_to_goal(robot_xy,self.pending_goal)
            if plan is None:
                return self._reject(now,'blocked_goal_unreachable_blacklisted')
            return self._accept(plan,now)
        excluded = [xy for xy,_ in self.blacklist] + [xy for xy,_,_ in self.no_information_goals]
        plan = self.planner.select_frontier(robot_xy,excluded)
        if plan is not None:
            self.replans = 0
            return self._accept(plan,now)
        self.reason = self.planner.last_reason
        if self.reason == 'waiting_for_safe_free_space':
            self.no_frontier_count = 0
            if self._safe_space_wait_since is None:
                self._safe_space_wait_since = now
            if now-self._safe_space_wait_since >= max(1.,self.config.safe_space_wait_timeout):
                self.mode,self.reason = 'failed','safe_free_space_unavailable'
                return ExplorerAction(cancel=True)
            return ExplorerAction()
        self._safe_space_wait_since = None
        if self.reason in ('waiting_for_initial_free_space','waiting_for_nearfield_connection',
                           'waiting_for_frontier_clearance'):
            waiting_reason = self.reason
            self.no_frontier_count = 0
            if not self.probe_used:
                probe = self.planner.select_probe(robot_xy,excluded)
                if probe is not None:
                    return self._accept(probe,now,bridge_status)
            else:
                if self._nearfield_wait_since is None:
                    self._nearfield_wait_since = now
                if now-self._nearfield_wait_since >= max(1.,self.config.nearfield_wait_timeout):
                    self.mode,self.reason = 'failed','probe_failed_nearfield'
                    return ExplorerAction(cancel=True)
            self.reason = ('waiting_for_frontier_clearance' if waiting_reason == 'waiting_for_frontier_clearance'
                           else 'waiting_for_nearfield_observations')
            return ExplorerAction()
        if self.reason == 'search_budget_exhausted':
            self.no_frontier_count = 0
            self.search_budget_failures += 1
            if self.search_budget_failures >= self.config.max_failures:
                self.mode, self.reason = 'failed', 'frontier_search_budget_exhausted'
                return ExplorerAction(cancel=True)
            return ExplorerAction()
        self.search_budget_failures = 0
        if self.reason == 'blacklisted_frontiers' and self.no_information_goals:
            self.no_frontier_count = 0
            if self.no_information_since is None:
                self.no_information_since = now
            if now-self.no_information_since > self.config.progress_timeout:
                self.mode,self.reason = 'failed','frontiers_without_information_gain'
                return ExplorerAction(cancel=True)
            self.reason = 'waiting_for_new_frontier_observations'
            return ExplorerAction()
        self.no_information_since = None
        if self.reason in ('no_frontiers','no_reachable_interior_frontier','unreachable_frontiers'):
            # Faster route monitoring must not turn one second of unchanged
            # frontier exhaustion into four independent completion votes.
            if self.no_frontier_count == 0 or now < self._last_frontier_exhaustion_vote:
                self._last_frontier_exhaustion_vote = -math.inf
            if now-self._last_frontier_exhaustion_vote >= 1.:
                self.no_frontier_count += 1
                self._last_frontier_exhaustion_vote = now
            if self.no_frontier_count >= self.config.finish_confirmations:
                self.mode = 'complete'
                self.reason = 'reachable_frontiers_exhausted'
                return ExplorerAction(cancel=True,save=True)
        else:
            self.no_frontier_count = 0
        return ExplorerAction()

    def status(self):
        return {'mode':self.mode,'known_area':round(self.planner.known_area,3),
                'known_fraction':round(self.planner.known_fraction,5),
                'goals_sent':self.goals_sent,'goal':None if self.active is None else list(self.active.goal),
                'active_expected_gain':None if self.active is None else round(self.active.information_gain,3),
                'active_route_length':None if self.active is None else round(self.active.length,3),
                'handoffs':self.handoffs,
                'reason':self.reason,'last_information_gain':round(self.last_information_gain,3),
                'cooled_frontiers':len(self.no_information_goals),
                'nearfield_probe':self.probe_stage,'probe_used':self.probe_used}


def create_ros_node(auto=False, robot='red_standard_robot1'):
    """ROS adapter imported only when the executable is actually launched."""
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from std_msgs.msg import Empty, String
    from exploration_freshness import ExplorationFreshness

    class AutonomousMapper(Node):
        def __init__(self):
            super().__init__('neupan_autonomous_mapper')
            cfg = ExplorerConfig()
            for field in fields(cfg):
                self.declare_parameter(field.name,getattr(cfg,field.name))
                setattr(cfg,field.name,self.get_parameter(field.name).value)
            self.declare_parameter('robot_ns',robot)
            self.declare_parameter('auto_start',auto)
            self.declare_parameter('map_topic','/neupan_map')
            self.declare_parameter('bridge_status_topic','/neupan_status')
            self.declare_parameter('path_topic','/initial_path')
            self.declare_parameter('cancel_topic','/neupan_cancel')
            self.declare_parameter('params_topic','/neupan_set_params')
            self.engine = ExplorationController(FrontierPlanner(cfg))
            self.pose, self.bridge, self.frame = None, {}, 'map'
            self.last_odom, self.last_map = None, None
            self.last_bridge = None
            self.freshness = ExplorationFreshness(cfg.map_timeout,cfg.odom_timeout)
            self.reset_at = -math.inf
            self.pending_speed_restore = None
            self.pending_speed_restore_goal = None
            ns = str(self.get_parameter('robot_ns').value).strip('/')
            self.path_pub = self.create_publisher(Path,self.get_parameter('path_topic').value,10)
            self.cancel_pub = self.create_publisher(Empty,self.get_parameter('cancel_topic').value,10)
            self.params_pub = self.create_publisher(String,self.get_parameter('params_topic').value,10)
            self.save_pub = self.create_publisher(String,'/neupan_save_map',10)
            self.status_pub = self.create_publisher(String,'/neupan_exploration_status',10)
            self.create_subscription(OccupancyGrid,self.get_parameter('map_topic').value,self.on_map,1)
            self.create_subscription(Odometry,f'/{ns}/chassis_odometry_gt',self.on_odom,10)
            self.create_subscription(String,self.get_parameter('bridge_status_topic').value,self.on_bridge,10)
            self.create_subscription(String,'/neupan_explore_control',self.on_control,10)
            self.create_subscription(Empty,'/neupan_reset_map',self.on_map_reset,10)
            self.create_timer(max(.20,float(cfg.selection_period)),self.select)
            self.create_timer(.5,self.publish_status)
            if self.get_parameter('auto_start').value:
                self.apply(self.engine.control('start',self.now()))
            self.get_logger().info('online frontier selector ready; motion is delegated to NeuPAN')

        def now(self):
            return self.get_clock().now().nanoseconds*1e-9

        def sync_clock(self):
            now = self.now()
            if self.freshness.observe_clock(now):
                # Old poses, plans and recovery requests belong to another
                # simulation epoch. Keep the user's paused/idle mode intact.
                self.reset_at = now
                self.pose, self.bridge = None, {}
                self.last_map = self.last_odom = self.last_bridge = None
                self.pending_speed_restore = self.pending_speed_restore_goal = None
                self.apply(self.engine.reset_map(now))
            return now

        def suspend_for_sensor(self, reason, now):
            self.apply(self.engine.control('pause',now))
            self.engine.reason = reason
            self.freshness.suspend(reason)

        def on_map(self,msg):
            now = self.sync_clock()
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if stamp < self.reset_at:
                return
            q = msg.info.origin.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            try:
                # Validate before changing the planner, but only commit the
                # source stamp after the map geometry has been accepted.
                previous = self.freshness.source['map']
                if not self.freshness.accept('map',stamp,now):
                    return
                self.engine.planner.update_map(np.asarray(msg.data).reshape(msg.info.height,msg.info.width),
                    msg.info.resolution,(msg.info.origin.position.x,msg.info.origin.position.y,yaw))
                self.frame = msg.header.frame_id or 'map'
                self.last_map = stamp
            except (ValueError,TypeError) as exc:
                self.freshness.source['map'] = previous
                self.get_logger().warning(f'ignored invalid online map: {exc}')

        def on_odom(self,msg):
            now = self.sync_clock()
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if not self.freshness.accept('odom',stamp,now):
                return
            p = msg.pose.pose.position
            if not np.isfinite([p.x,p.y]).all():
                # A malformed pose must not extend freshness either.
                self.freshness.source['odom'] = self.last_odom
                return
            self.pose = (p.x,p.y)
            self.last_odom = stamp

        def on_bridge(self,msg):
            now = self.sync_clock()
            try:
                data = json.loads(msg.data)
                if isinstance(data,dict):
                    self.bridge = data
                    self.last_bridge = now
            except (ValueError,TypeError):
                pass

        def on_control(self,msg):
            now = self.sync_clock()
            self.freshness.clear_wait()
            self.apply(self.engine.control(msg.data.strip().lower(),now))
            self.publish_status()

        def on_map_reset(self,_msg):
            self.reset_at = self.sync_clock()
            self.freshness.invalidate_map()
            self.last_map = None
            self.apply(self.engine.reset_map(self.reset_at))
            self.publish_status()

        def apply(self,action):
            if action.cancel:
                self.cancel_pub.publish(Empty())
            if action.parameters is not None:
                if action.restore_speed:
                    # DDS topics have independent ordering. Restore the higher
                    # speed after stopping, or acknowledging a new manual goal;
                    # an old probe must never inherit that higher limit.
                    self.pending_speed_restore = action.parameters
                    self.pending_speed_restore_goal = self.bridge.get('goal')
                else:
                    self.params_pub.publish(String(data=json.dumps(action.parameters)))
                    self.pending_speed_restore = None
            if action.save:
                self.save_pub.publish(String(data=''))
            if action.path is not None:
                message = Path()
                message.header.frame_id = self.frame
                message.header.stamp = self.get_clock().now().to_msg()
                for index,(x,y) in enumerate(action.path):
                    pose = PoseStamped()
                    pose.header = message.header
                    pose.pose.position.x,pose.pose.position.y = float(x),float(y)
                    a,b = (action.path[index],action.path[index+1]) if index+1 < len(action.path) else (action.path[index-1],action.path[index])
                    yaw = math.atan2(b[1]-a[1],b[0]-a[0])
                    pose.pose.orientation.z,pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
                    message.poses.append(pose)
                self.path_pub.publish(message)
                self.get_logger().info(f'exploration route: {len(action.path)} points -> {self.engine.active.goal}')

        def select(self):
            try:
                now = self.sync_clock()
                waiting = self.freshness.waiting_reason
                if waiting is not None:
                    if self.engine.mode != 'paused' or self.engine.reason != waiting:
                        self.freshness.clear_wait()
                    elif self.freshness.can_resume(now,self.bridge,self.last_bridge):
                        self.freshness.clear_wait()
                        self.apply(self.engine.control('start',now))
                        self.engine.reason = 'sensor_streams_recovered'
                        # Let queued observations settle before a new search;
                        # the cancelled old path is never restored.
                        return
                    else:
                        return
                if self.pending_speed_restore is not None:
                    goal,self_previous = self.bridge.get('goal'),self.pending_speed_restore_goal
                    new_manual_goal = (self.engine.mode == 'paused' and goal is not None
                                       and self_previous is not None
                                       and math.dist(goal[:2],self_previous[:2])>.3)
                    stopped = (self.bridge.get('mode') in ('idle','arrived','failed')
                               and self.bridge.get('measured_speed',1.)<.12)
                    if stopped or new_manual_goal:
                        self.params_pub.publish(String(data=json.dumps(self.pending_speed_restore)))
                        self.pending_speed_restore = None
                    else:
                        return
                if self.engine.mode == 'exploring':
                    stale = self.freshness.reason(now)
                    # At startup/reset the controller already waits for the
                    # missing map/pose, without creating a paused state.
                    if self.pose is None or self.engine.planner.data is None:
                        stale = None
                    if stale:
                        self.suspend_for_sensor(stale,now)
                        return
                epoch = self.freshness.epoch
                action = self.engine.tick(self.pose,self.bridge,now)
                # A synchronous search may have occupied this callback for a
                # long time. Never publish its path after input source expiry.
                after = self.sync_clock()
                if self.freshness.epoch != epoch:
                    return
                if action.path is not None and self.freshness.reason(after) is not None:
                    self.suspend_for_sensor(self.freshness.reason(after),after)
                    return
                self.apply(action)
            except Exception as exc:
                self.engine.mode,self.engine.reason = 'failed',f'exploration_error: {exc}'
                self.apply(ExplorerAction(cancel=True,parameters=self.engine._restore_probe_speed(),
                                          restore_speed=True))
                self.get_logger().error(self.engine.reason)

        def publish_status(self):
            status = self.engine.status()
            status['automatic_sensor_wait'] = self.freshness.waiting_reason is not None
            self.status_pub.publish(String(data=json.dumps(status,ensure_ascii=False)))

    return AutonomousMapper()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--auto',action='store_true',help='start exploration immediately; default is idle')
    parser.add_argument('--robot',default='red_standard_robot1',help='odometry robot namespace')
    args,ros_args = parser.parse_known_args()
    import rclpy
    rclpy.init(args=ros_args)
    node = create_ros_node(args.auto,args.robot)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if rclpy.ok():
            node.apply(node.engine.control('stop',node.now()))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
