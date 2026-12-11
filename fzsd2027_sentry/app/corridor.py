"""MPC comfort for a verified PGM corridor; physical footprint is never changed."""
import math
import numpy as np


def bilateral_obstacles(occupied,origin,resolution,point,direction,reach=.50):
    """A tight passage has nearby walls on both sides, not just one corner."""
    tangent=np.asarray(direction,dtype=float);length=np.linalg.norm(tangent)
    if length<1e-8:return False
    normal=np.array([-tangent[1],tangent[0]])/length
    offset=np.arange(resolution/2,reach+1e-9,resolution/2)
    height,width=occupied.shape
    for side in (-1,1):
        xy=np.asarray(point)+side*offset[:,None]*normal
        cells=np.floor((xy-origin)/resolution).astype(int)
        valid=(cells[:,0]>=0)&(cells[:,0]<width)&(cells[:,1]>=0)&(cells[:,1]<height)
        if not np.any(occupied[height-1-cells[valid,1],cells[valid,0]]):return False
    return True


def limits(centre_distance,footprint_radius,cell_padding,minimum,maximum,reference_speed):
    values=(centre_distance,footprint_radius,cell_padding,minimum,maximum,reference_speed)
    if not all(math.isfinite(v) for v in values) or min(values)<0 or maximum<minimum:
        raise ValueError('invalid corridor geometry or comfort settings')
    available=max(0.,centre_distance-footprint_radius-cell_padding)
    # A fixed 3cm comfort floor exceeded the conservatively available 1.5cm
    # in a certified .70m passage. This is extra MPC comfort, not the physical
    # body or collision stop threshold; keep its floor below that budget.
    d_min=min(minimum,max(.005,.45*available))
    d_max=min(maximum,max(d_min+.01,.85*available))
    cap=min(reference_speed,.30+2.8*available)
    return dict(available=available,d_min=d_min,d_max=d_max,speed_cap=cap)
