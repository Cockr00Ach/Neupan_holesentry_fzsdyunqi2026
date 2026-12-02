"""Experimental scan-only terrain labels; no ROS, map mutation, or motion output.

The output contains measured endpoints only. A slope-consistent ground label is
not proof that the unsampled space between endpoints supports a wheel. Unknown
ground, holes and negative-obstacle boundaries must stay non-traversable in the
consumer's support grid. This module is a prototype, not an enabled bridge mode.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class TerrainConfig:
    cell_size: float = .10
    max_slope_degrees: float = 12.
    max_link_distance: float = .30
    seed_tolerance: float = .045
    link_noise: float = .015
    vertical_span_limit: float = .065
    ground_band: float = .055
    negative_height: float = .08
    obstacle_height: float = .10
    normal_radius: float = .45
    normal_min_neighbors: int = 6
    surface_rms_limit: float = .025
    max_range: float = 12.
    chassis_clearance: float = .076
    half_length: float = .40
    half_width: float = .35
    self_ceiling: float = .65


@dataclass
class TerrainEvidence:
    world_points: np.ndarray
    ground: np.ndarray
    obstacle: np.ndarray
    unsupported: np.ndarray
    negative: np.ndarray
    cell_xy: np.ndarray
    cell_height: np.ndarray
    ground_cells: np.ndarray
    vertical_cells: np.ndarray
    surface_slope_degrees: np.ndarray
    surface_rms: np.ndarray
    support_origin: np.ndarray
    support_normal: np.ndarray


def quaternion_matrix(quaternion_xyzw):
    q = np.asarray(quaternion_xyzw, dtype=float).reshape(4)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(q).all() or norm < 1e-9:
        raise ValueError('orientation must be a finite nonzero quaternion')
    x,y,z,w = q/norm
    return np.array([
        [1.-2.*(y*y+z*z), 2.*(x*y-z*w), 2.*(x*z+y*w)],
        [2.*(x*y+z*w), 1.-2.*(x*x+z*z), 2.*(y*z-x*w)],
        [2.*(x*z-y*w), 2.*(y*z+x*w), 1.-2.*(x*x+y*y)]])


def _surface_gradients(xy, height, config):
    """Fit observed local surfaces; height noise must not enlarge slope limits."""
    n = len(xy)
    if not n:
        return np.empty(0),np.empty(0),np.empty(0,dtype=bool)
    count = min(16,n)
    distance,index = cKDTree(xy).query(xy,k=count)
    if count == 1:
        distance,index = distance[:,None],index[:,None]
    weight = (distance<=config.normal_radius).astype(float)
    delta = xy[index]-xy[:,None,:]
    z = height[index]-height[:,None]
    total = np.maximum(1.,weight.sum(axis=1))
    mean_xy = np.sum(delta*weight[:,:,None],axis=1)/total[:,None]
    mean_z = np.sum(z*weight,axis=1)/total
    centered = delta-mean_xy[:,None,:]
    cz = z-mean_z[:,None]
    x,y = centered[:,:,0],centered[:,:,1]
    xx,yy,xycov = (np.sum(weight*term,axis=1) for term in (x*x,y*y,x*y))
    xz,yz = np.sum(weight*x*cz,axis=1),np.sum(weight*y*cz,axis=1)
    determinant = xx*yy-xycov*xycov
    reliable = ((total>=config.normal_min_neighbors)&(determinant>1e-8)
                &(determinant>1e-3*xx*yy))
    divisor = np.where(reliable,determinant,1.)
    a,b = (xz*yy-yz*xycov)/divisor,(yz*xx-xz*xycov)/divisor
    rms = np.sqrt(np.sum(weight*(cz-a[:,None]*x-b[:,None]*y)**2,axis=1)/total)
    slope = np.degrees(np.arctan(np.hypot(a,b)))
    slope[~reliable],rms[~reliable] = np.inf,np.inf
    return slope,rms,reliable


def classify_terrain(sensor_points, chassis_position, quaternion_xyzw,
                     sensor_offset=(0.,0.,.43), config=None):
    """Classify actual endpoints using current support and observed slope links.

    Sensor offset is the *actual ray origin* relative to the chassis, including
    the SDF sensor-local .03 m pose; the supplied header TF alone omits it.
    Inputs must already be aligned to the scan's source timestamp by the caller.
    World ground cells are connected only through finite-length, slope-bounded
    observed samples, and links cannot cross an observed vertical column.
    This label graph does not fill the intervening unknown map cells.
    """
    cfg = config or TerrainConfig()
    position = np.asarray(chassis_position, dtype=float).reshape(3)
    offset = np.asarray(sensor_offset, dtype=float).reshape(3)
    if not np.isfinite(position).all() or not np.isfinite(offset).all():
        raise ValueError('position and sensor offset must be finite')
    if not (0.<cfg.cell_size<=cfg.max_link_distance and 0.<cfg.max_slope_degrees<45.):
        raise ValueError('invalid terrain resolution or slope limit')
    rotation = quaternion_matrix(quaternion_xyzw)
    raw = np.asarray(sensor_points, dtype=float).reshape(-1,3)
    finite = np.isfinite(raw).all(axis=1)
    body = raw+offset
    self_hit = ((np.abs(body[:,0])<=cfg.half_length)
                &(np.abs(body[:,1])<=cfg.half_width)
                &(body[:,2]+cfg.chassis_clearance<=cfg.self_ceiling))
    keep = finite & (np.linalg.norm(raw[:,:2],axis=1)<=cfg.max_range) & ~self_hit
    body = body[keep]
    world = body@rotation.T+position
    support_normal = rotation[:,2]
    support_origin = position-cfg.chassis_clearance*support_normal
    if support_normal[2] < .5:
        raise ValueError('support attitude too steep for this terrain prototype')
    empty = np.empty((0,3), dtype=float)
    if not len(world):
        return TerrainEvidence(world,empty,empty,empty,empty,
            np.empty((0,2)),np.empty(0),np.empty(0,dtype=bool),
            np.empty(0,dtype=bool),np.empty(0),np.empty(0),support_origin,support_normal)

    cells = np.floor(world[:,:2]/cfg.cell_size).astype(np.int64)
    unique,inverse = np.unique(cells,axis=0,return_inverse=True)
    order = np.lexsort((world[:,2],inverse))
    sorted_ids = inverse[order]
    starts = np.r_[0,np.flatnonzero(np.diff(sorted_ids))+1]
    counts = np.diff(np.r_[starts,len(order)])
    # A robust low-layer representative, rather than the very lowest noisy ray.
    low_index = order[starts+np.floor((counts-1)*.2).astype(int)]
    high_index = order[starts+np.ceil((counts-1)*.8).astype(int)]
    representative = world[low_index]
    span = world[high_index,2]-world[low_index,2]
    vertical = span > cfg.vertical_span_limit
    xy,height = representative[:,:2],representative[:,2]
    plane_height = (support_origin[2]
        -(xy-support_origin[:2])@support_normal[:2]/support_normal[2])
    seed = (np.abs(height-plane_height)<=cfg.seed_tolerance) & ~vertical
    slope,rms,reliable = _surface_gradients(xy,height,cfg)
    smooth = (slope<=cfg.max_slope_degrees)&(rms<=cfg.surface_rms_limit)
    candidate = ~vertical & (smooth | (seed&~reliable))
    valid = np.flatnonzero(candidate)
    reachable = np.zeros(len(unique),dtype=bool)
    if len(valid):
        pairs = cKDTree(xy[valid]).query_pairs(cfg.max_link_distance,
                                             output_type='ndarray')
        if len(pairs):
            a,b = valid[pairs[:,0]],valid[pairs[:,1]]
            distance = np.linalg.norm(xy[a]-xy[b],axis=1)
            allowed = (np.abs(height[a]-height[b])
                       <= math.tan(math.radians(cfg.max_slope_degrees))*distance+cfg.link_noise)
            # Do not hop a measured wall/step face using a long diagonal link.
            if vertical.any() and allowed.any():
                origin = unique.min(axis=0)
                shape = tuple((unique.max(axis=0)-origin+1)[::-1])
                blocked = np.zeros(shape,dtype=bool)
                marked = unique[vertical]-origin
                blocked[marked[:,1],marked[:,0]] = True
                ids = np.flatnonzero(allowed)
                samples = max(2,int(math.ceil(cfg.max_link_distance/(cfg.cell_size*.5)))+1)
                fraction = np.linspace(0.,1.,samples)
                segments = (xy[a[ids],None,:]+fraction[None,:,None]
                            *(xy[b[ids]]-xy[a[ids]])[:,None,:])
                raster = np.floor(segments/cfg.cell_size).astype(int)-origin
                allowed[ids] &= ~blocked[raster[:,:,1],raster[:,:,0]].any(axis=1)
            pairs = pairs[allowed]
        sources = np.r_[pairs[:,0],pairs[:,1]] if len(pairs) else np.empty(0,dtype=int)
        targets = np.r_[pairs[:,1],pairs[:,0]] if len(pairs) else np.empty(0,dtype=int)
        graph = coo_matrix((np.ones(len(sources)),(sources,targets)),
                           shape=(len(valid),len(valid))).tocsr()
        _,labels = connected_components(graph,directed=False)
        seeded = np.unique(labels[seed[valid]])
        reachable[valid] = np.isin(labels,seeded)
    point_ground = reachable[inverse] & (np.abs(world[:,2]-height[inverse])<=cfg.ground_band)
    own_plane = (support_origin[2]
        -(world[:,:2]-support_origin[:2])@support_normal[:2]/support_normal[2])
    negative = ~point_ground & ~vertical[inverse] & (world[:,2]<own_plane-cfg.negative_height)
    obstacle = (~point_ground & ~negative
                & (vertical[inverse] | (world[:,2]>=own_plane+cfg.obstacle_height)))
    unsupported = ~(point_ground | negative | obstacle)
    return TerrainEvidence(world,world[point_ground],world[obstacle],world[unsupported],
        world[negative],xy,height,reachable,vertical,slope,rms,support_origin,support_normal)
