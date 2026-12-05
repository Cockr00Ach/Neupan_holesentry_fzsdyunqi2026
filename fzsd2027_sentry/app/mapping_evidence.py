"""Map-only endpoint evidence from the original, unthinned 3-D scan.

The obstacle cloud used by NeuPAN is not changed. A high return never proves
free floor along its projected ray. Ground endpoints near any observed solid
surface are excluded before voxel reduction to avoid erasing obstacle edges.
"""
import numpy as np
from scipy.spatial import cKDTree


def self_hit_mask(points, half_length, half_width, ceiling):
    """Classify self returns in chassis axes, before any world-yaw rotation."""
    points = np.asarray(points)
    return ((np.abs(points[:,0])<=half_length)&(np.abs(points[:,1])<=half_width)
            &(points[:,2]<=ceiling))


def endpoint_evidence(points, *, ground_clearance=.10, max_height=.70,
                      max_range=12., half_length=.35, half_width=.30,
                      resolution=.05, obstacle_guard=.10, footprint_radius=.20,
                      ground_tolerance=None):
    """Return body-frame [x,y,ground_z,evidence] rows, 0=free and 1=solid.

    ``points`` has ground-referenced z but body-frame xy. The small inscribed
    footprint disk records the area the robot actually occupies, rather than
    inventing a free disk around it. The simulator collision footprint contains
    this .20 m disk for all heading angles.
    """
    pts = np.asarray(points,dtype=float).reshape(-1,3)
    ranges = np.linalg.norm(pts[:,:2],axis=1)
    valid = np.isfinite(pts).all(axis=1)&(ranges<=max_range)
    self_hit = self_hit_mask(pts,half_length,half_width,max_height)
    valid &= ~self_hit
    solid = pts[valid&(pts[:,2]>=ground_clearance)]
    floor_limit = ground_clearance if ground_tolerance is None else float(ground_tolerance)
    if not np.isfinite(floor_limit) or not 0 < floor_limit <= ground_clearance:
        raise ValueError('ground tolerance must be positive and no higher than obstacle clearance')
    ground = pts[valid&(pts[:,2]>=-.03)&(pts[:,2]<floor_limit)]
    obstacle = solid[solid[:,2]<=max_height]
    # An actual floor endpoint below a high ceiling is still floor. Only
    # returns within collision height may veto it; high beams alone still
    # never create free floor or free projected rays.
    tree = cKDTree(obstacle[:,:2]) if len(obstacle) else None
    if len(ground) and tree is not None:
        ground = ground[tree.query(ground[:,:2])[0]>=obstacle_guard]
    if footprint_radius>0:
        # This disk is rotated and translated into a world-aligned map later.
        # A body grid spaced exactly one map cell apart aliases against that
        # lattice, leaving holes even inside the physically occupied disk.
        # Denser samples change coverage, never the physical footprint radius.
        footprint_step = resolution*.5
        grid = np.arange(-footprint_radius,footprint_radius+footprint_step*.25,footprint_step)
        xx,yy = np.meshgrid(grid,grid)
        inside = xx*xx+yy*yy<=footprint_radius**2+1e-10
        footprint = np.column_stack([xx[inside],yy[inside],np.zeros(inside.sum())])
        if tree is not None:
            footprint = footprint[tree.query(footprint[:,:2])[0]>=obstacle_guard]
        ground = np.vstack([ground,footprint])

    def samples(values, evidence, body_voxel=False):
        if not len(values):
            return np.empty((0,4),dtype=np.float32)
        # Distinct ground returns in one body voxel can land in different map
        # cells after the scan-time pose transform. Retain those observations;
        # GridMapper deduplicates the actual world cells once per scan. Only
        # exact XY duplicates are redundant before that transform.
        keys = (np.floor(values[:,:2]/resolution).astype(np.int64)
                if body_voxel else values[:,:2])
        _,index = np.unique(keys,axis=0,return_index=True)
        values = values[np.sort(index)]
        return np.column_stack([values,np.full(len(values),evidence)]).astype(np.float32)

    return np.vstack([samples(ground,0.),samples(obstacle,1.,body_voxel=True)])
