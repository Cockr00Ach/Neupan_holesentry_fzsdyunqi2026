"""Unintegrated, pure planning helpers for real-observation cleanup and docking.

These functions never alter an occupancy grid or issue robot commands. A caller
must validate returned reference routes with the live exploration planner and
measure actual information gain. Annular visibility is an observation estimate,
not a promise that every ground cell intersects a discrete lidar beam.
"""
from dataclasses import dataclass, replace
import math

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class CleanupConfig:
    navigation_clearance: float = .55
    viewpoint_clearance: float = .75
    gap_closing_radius: float = .12
    footprint_radius: float = .20
    blind_radius: float = 1.05
    observation_radius: float = 3.5
    target_near_free: float = .10
    minimum_expected_area: float = .025
    minimum_actual_area: float = .025
    min_view_distance: float = .80
    max_view_distance: float = 4.5
    viewpoint_step: float = .25
    viewpoint_spacing: float = .45
    visibility_rays: int = 360
    shortlist: int = 24
    max_views: int = 24
    max_distance: float = 100.
    max_seconds: float = 180.
    max_consecutive_no_gain: int = 3
    strict_inflation: float = .75
    minimum_docking_component_area: float = 10.


@dataclass(frozen=True)
class ViewOutcome:
    goal: tuple
    actual_new_area: float
    actual_distance: float


@dataclass(frozen=True)
class CleanupView:
    goal: tuple
    expected_area: float
    approximate_travel: float
    score: float
    predicted_cells: tuple


@dataclass(frozen=True)
class DockingPair:
    dock: tuple
    navigation_test_goal: tuple
    component_area: float
    approach_distance: float


@dataclass(frozen=True)
class VerifiedDock:
    dock: tuple
    dock_plan: object
    navigation_target: tuple
    strict_navigation_path: tuple
    actual_clearance: float
    strict_component_area: float
    already_suitable: bool
    minimum_clearance_at_035_arrival: float


def _geometry(data, resolution, origin):
    grid = np.asarray(data)
    origin = np.asarray(origin, dtype=float).ravel()
    if len(origin)==2:
        origin = np.r_[origin,0.]
    if (grid.ndim!=2 or not grid.size or len(origin)!=3
            or not np.isfinite(origin).all() or not math.isfinite(resolution)
            or resolution<=0):
        raise ValueError('invalid grid geometry')
    return grid,float(resolution),origin


def _to_cells(points, resolution, origin):
    points = np.asarray(points,dtype=float).reshape(-1,2)-origin[:2]
    c,s=math.cos(origin[2]),math.sin(origin[2])
    return np.floor(points@np.array([[c,-s],[s,c]])/resolution).astype(int)


def _to_world(cells, resolution, origin):
    local=(np.asarray(cells,dtype=float)+.5)*resolution
    c,s=math.cos(origin[2]),math.sin(origin[2])
    return local@np.array([[c,s],[-s,c]])+origin[:2]


def _disk(radius):
    radius=max(0,int(radius))
    yy,xx=np.mgrid[-radius:radius+1,-radius:radius+1]
    return xx*xx+yy*yy<=radius*radius


def _context(data,resolution,origin,robot_xy,cfg):
    grid,resolution,origin=_geometry(data,resolution,origin)
    free=(grid>=0)&(grid<=25)
    occupied=grid>=65
    unknown=~(free|occupied)
    support=free.copy()
    gap=int(round(cfg.gap_closing_radius/resolution))
    if gap:
        support|=ndimage.binary_closing(free,structure=_disk(gap))&~occupied
    start=_to_cells([robot_xy],resolution,origin)[0]
    if not (0<=start[0]<grid.shape[1] and 0<=start[1]<grid.shape[0]):
        raise ValueError('robot outside grid')
    yy,xx=np.indices(grid.shape)
    # Match the existing exploration-only reference support. This temporary
    # mask is never exported as map evidence and never overrides occupied cells.
    support|=((xx-start[0])**2+(yy-start[1])**2)*resolution**2<=min(.20,cfg.footprint_radius)**2
    support&=~occupied
    clearance=ndimage.distance_transform_edt(np.pad(~occupied,1))[1:-1,1:-1]*resolution
    navigation=support&(clearance>=cfg.navigation_clearance)
    labels,_=ndimage.label(navigation)
    start_label=labels[start[1],start[0]]
    reachable=(labels==start_label) if start_label else np.zeros_like(free)
    return grid,resolution,origin,free,occupied,unknown,clearance,reachable


def cleanup_budget_reason(outcomes, elapsed_active_seconds, config=None):
    """Return a bounded stopping reason; never return exploration 'complete'."""
    cfg=config or CleanupConfig()
    if len(outcomes)>=cfg.max_views:
        return 'cleanup_view_budget_exhausted'
    if sum(max(0.,o.actual_distance) for o in outcomes)>=cfg.max_distance:
        return 'cleanup_distance_budget_exhausted'
    if elapsed_active_seconds>=cfg.max_seconds:
        return 'cleanup_time_budget_exhausted'
    failures=0
    for outcome in reversed(outcomes):
        if outcome.actual_new_area>=cfg.minimum_actual_area:
            break
        failures+=1
    if failures>=cfg.max_consecutive_no_gain:
        return 'cleanup_without_observation_gain'
    return None


def visible_unknown_cells(occupied, targets, resolution, origin, viewpoint, config=None):
    """Predict line-of-sight targets outside the measured ground blind ring."""
    cfg=config or CleanupConfig()
    occupied=np.asarray(occupied,dtype=bool)
    targets=np.asarray(targets,dtype=bool)
    if occupied.shape!=targets.shape:
        raise ValueError('target and obstacle geometry differ')
    _,resolution,origin=_geometry(occupied,resolution,origin)
    radius=max(cfg.blind_radius,cfg.observation_radius)
    count=max(1,int(math.ceil(radius/(resolution*.5))))
    step=radius/count
    distances=(np.arange(count)+.5)*step
    angles=np.arange(max(32,cfg.visibility_rays))*2.*math.pi/max(32,cfg.visibility_rays)
    xy=np.asarray(viewpoint)+np.column_stack([np.cos(angles),np.sin(angles)])[:,None,:]*distances[None,:,None]
    cells=_to_cells(xy.reshape(-1,2),resolution,origin).reshape(len(angles),count,2)
    xx,yy=cells[:,:,0],cells[:,:,1]
    inside=(xx>=0)&(xx<occupied.shape[1])&(yy>=0)&(yy<occupied.shape[0])
    xx=np.clip(xx,0,occupied.shape[1]-1);yy=np.clip(yy,0,occupied.shape[0]-1)
    blocking=ndimage.binary_dilation(occupied,structure=np.ones((3,3)))
    hidden=np.maximum.accumulate(~inside|blocking[yy,xx],axis=1)
    valid=(inside&~hidden&targets[yy,xx]
           &(distances[None,:]>=cfg.blind_radius))
    return tuple(np.unique((yy*occupied.shape[1]+xx)[valid]).tolist())


def cleanup_viewpoints(data,resolution,origin,robot_xy,outcomes=(),focus_xy=None,config=None):
    """Rank observed-free, connected views; callers must validate live routes.

    ``focus_xy`` optionally limits target holes to the future docking disk.
    Expected gain excludes the 1.05 m ground blind ring and known-wall shadows.
    """
    cfg=config or CleanupConfig()
    grid,resolution,origin,free,occupied,unknown,clearance,reachable=_context(
        data,resolution,origin,robot_xy,cfg)
    distance_to_free=ndimage.distance_transform_edt(~free)*resolution
    targets=(unknown&(distance_to_free<=cfg.target_near_free+1e-9)
             &(clearance>=cfg.strict_inflation+resolution))
    yy,xx=np.indices(grid.shape)
    world=_to_world(np.column_stack([xx.ravel(),yy.ravel()]),resolution,origin).reshape(*grid.shape,2)
    if focus_xy is not None:
        targets&=np.linalg.norm(world-np.asarray(focus_xy),axis=2)<=cfg.strict_inflation+.15
    if not np.any(targets):
        return []
    travel=np.linalg.norm(world-np.asarray(robot_xy),axis=2)
    candidates=(free&reachable&(clearance>=cfg.viewpoint_clearance)
                &(travel>=cfg.min_view_distance)&(travel<=cfg.max_view_distance))
    stride=max(1,int(round(cfg.viewpoint_step/resolution)))
    candidates&=(xx%stride==0)&(yy%stride==0)
    for outcome in outcomes:
        exclusion=.65 if outcome.actual_new_area<cfg.minimum_actual_area else .30
        candidates&=np.linalg.norm(world-np.asarray(outcome.goal),axis=2)>=exclusion
    outer=2*int(math.ceil(cfg.observation_radius/resolution))+1
    inner=2*int(math.floor(cfg.blind_radius/resolution))+1
    approximate=(ndimage.uniform_filter(targets.astype(float),size=outer)*outer**2
                 -ndimage.uniform_filter(targets.astype(float),size=inner)*inner**2)
    approximate/=1.+.6*travel
    rows,cols=np.nonzero(candidates)
    order=np.argsort(approximate[rows,cols])[::-1]
    chosen=[]
    for index in order:
        point=world[rows[index],cols[index]]
        if all(np.linalg.norm(point-other)>=cfg.viewpoint_spacing for other in chosen):
            chosen.append(point)
        if len(chosen)>=cfg.shortlist:
            break
    result=[]
    for point in chosen:
        visible=visible_unknown_cells(occupied,targets,resolution,origin,point,cfg)
        gain=len(visible)*resolution**2
        if gain<cfg.minimum_expected_area:
            continue
        distance=float(np.linalg.norm(point-np.asarray(robot_xy)))
        result.append(CleanupView(tuple(point),gain,distance,gain/(1.+.6*distance),visible))
    return sorted(result,key=lambda view:view.score,reverse=True)


def docking_pairs(data,resolution,origin,robot_xy,visited_xy,config=None):
    """Find already strict-free visited docking/test pairs without editing a map.

    Each pair is in one four-connected strict component and two to five metres
    apart. The coarse approach and strict post-save route still need the normal
    planner's current path validation before dispatch.
    """
    cfg=config or CleanupConfig()
    grid,resolution,origin,free,_,_,_,reachable=_context(data,resolution,origin,robot_xy,cfg)
    strict=ndimage.distance_transform_edt(free)*resolution>=cfg.strict_inflation
    labels,count=ndimage.label(strict)
    areas=np.bincount(labels.ravel())*resolution**2
    if count==0:
        return []
    points=np.asarray(visited_xy,dtype=float).reshape(-1,2)
    if not len(points):
        return []
    _,indices=np.unique(np.floor(points/.10).astype(int),axis=0,return_index=True)
    points=points[np.sort(indices)]
    cells=_to_cells(points,resolution,origin)
    inside=(cells[:,0]>=0)&(cells[:,0]<grid.shape[1])&(cells[:,1]>=0)&(cells[:,1]<grid.shape[0])
    points,cells=points[inside],cells[inside]
    valid=strict[cells[:,1],cells[:,0]]&reachable[cells[:,1],cells[:,0]]
    points,cells=points[valid],cells[valid]
    component=labels[cells[:,1],cells[:,0]]
    results=[]
    for index in np.argsort(np.linalg.norm(points-np.asarray(robot_xy),axis=1))[:256]:
        cid=int(component[index])
        if areas[cid]<cfg.minimum_docking_component_area:
            continue
        distance=np.linalg.norm(points-points[index],axis=1)
        choices=np.flatnonzero((component==cid)&(distance>2.)&(distance<5.))
        if not len(choices):
            continue
        other=int(choices[np.argmin(np.abs(distance[choices]-3.))])
        results.append(DockingPair(tuple(points[index]),tuple(points[other]),float(areas[cid]),
            float(np.linalg.norm(points[index]-np.asarray(robot_xy)))))
        if len(results)>=12:
            break
    return results


def select_verified_dock(planner,current_xy,visited_xy,*,strict_inflation=.75,
                         preferred_clearance=1.15,max_candidates=6):
    """Return a verified real docking action, never modify or save a map.

    This helper is intentionally unintegrated. ``planner`` is the normal online
    FrontierPlanner. Its public route method validates the actual approach;
    a separate planner validates unknown-blocked post-save navigation. A caller
    must dispatch ``dock_plan`` and confirm actual stopped-pose strict clearance
    before reporting completion. A limited search returning None is not proof
    that no dock exists, and must never cause a false 'complete'.

    New docking goals are world grid centres with >=1.15 m blocked-cell distance
    when available, giving the .35 m arrival circle an additional half-cell
    margin above .75 m. An already-suitable stationary pose needs no relocation.
    Navigation test targets are actual recorded own-odometry points, 2--5 m away.
    """
    if (planner.data is None or not np.isfinite(current_xy[:2]).all()
            or strict_inflation<=0 or max_candidates<1):
        return None
    if not planner._prepare(current_xy):
        return None
    grid,resolution,origin=_geometry(planner.data,planner.resolution,planner.origin)
    free=(grid>=0)&(grid<=planner.config.free_threshold)
    distance=ndimage.distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*resolution
    strict=free&(distance>=strict_inflation)
    labels,count=ndimage.label(strict)
    if not count:
        return None
    areas=np.bincount(labels.ravel())*resolution**2
    visited=np.asarray(visited_xy,dtype=float).reshape(-1,2)
    visited=visited[np.isfinite(visited).all(axis=1)]
    if not len(visited):
        return None
    cells=_to_cells(visited,resolution,origin)
    inside=(cells[:,0]>=0)&(cells[:,0]<grid.shape[1])&(cells[:,1]>=0)&(cells[:,1]<grid.shape[0])
    visited,cells=visited[inside],cells[inside]
    valid=strict[cells[:,1],cells[:,0]]
    visited,cells=visited[valid],cells[valid]
    if not len(visited):
        return None
    _,indices=np.unique(cells,axis=0,return_index=True)
    visited,cells=visited[np.sort(indices)],cells[np.sort(indices)]
    components=labels[cells[:,1],cells[:,0]]

    # Use the production path validator against a strictly known-free mask.
    # This is a private temporary routing input, never an updated OccupancyGrid.
    strict_config=replace(planner.config,inflation_radius=0.,goal_clearance=0.,
                          gap_closing_radius=0.,footprint_seed_radius=0.)
    strict_planner=type(planner)(strict_config)
    strict_planner.update_map(np.where(strict,0,100),resolution,origin)

    def verify(point,approach,already):
        cell=_to_cells([point],resolution,origin)[0]
        cid=int(labels[cell[1],cell[0]])
        if not cid:
            return None
        separation=np.linalg.norm(visited-np.asarray(point),axis=1)
        options=np.flatnonzero((components==cid)&(separation>2.)&(separation<5.))
        for index in sorted(options,key=lambda i:abs(separation[i]-3.))[:3]:
            route=strict_planner.plan_to_goal(point,visited[index])
            if route is None:
                continue
            clearance=float(distance[cell[1],cell[0]])
            guaranteed=(clearance if already else
                        clearance-.35-resolution*math.sqrt(2.)/2.)
            return VerifiedDock(tuple(point),approach,tuple(visited[index]),tuple(route.path),
                clearance,float(areas[cid]),already,guaranteed)
        return None

    current_cell=_to_cells([current_xy],resolution,origin)[0]
    if strict[current_cell[1],current_cell[0]]:
        already=verify(tuple(current_xy[:2]),None,True)
        if already is not None:
            return already

    # A newly dispatched dock must provide arrival slack; do not fall back to
    # a .75-clear cell whose .35 m approach stopping circle crosses unknown.
    required=max(float(preferred_clearance),strict_inflation+.35+resolution*math.sqrt(2.)/2.)
    allowed=free&planner.reachable&(distance>=required)
    rows,cols=np.nonzero(allowed)
    if not len(rows):
        return None
    world=_to_world(np.column_stack([cols,rows]),resolution,origin)
    order=np.argsort(np.linalg.norm(world-np.asarray(current_xy[:2]),axis=1))
    tried=[]
    routed=0
    for index in order:
        point=world[index]
        if any(np.linalg.norm(point-other)<.5 for other in tried):
            continue
        cid=int(labels[rows[index],cols[index]])
        separation=np.linalg.norm(visited-point,axis=1)
        if not np.any((components==cid)&(separation>2.)&(separation<5.)):
            continue
        tried.append(point)
        approach=planner.plan_to_goal(current_xy,point)
        routed+=1
        if approach is not None:
            result=verify(point,approach,False)
            if result is not None:
                return result
        if routed>=max_candidates:
            break
    return None
