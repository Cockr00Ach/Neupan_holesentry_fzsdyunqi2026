"""Time alignment for a chassis-mounted scan; independent of the gimbal angle."""
from bisect import bisect_right
import math
import numpy as np


def pose_at_time(history, stamp, max_extrapolation=.06):
    """Interpolate [stamp,x,y,yaw,world_vx,world_vy,wz] samples at scan time."""
    if not history or not math.isfinite(stamp):
        return None
    entries=list(history)
    if stamp<entries[0][0]-1e-9:
        return None
    index=bisect_right([p[0] for p in entries],stamp)
    if index==len(entries):
        last=np.asarray(entries[-1],dtype=float)
        dt=stamp-last[0]
        if dt>max_extrapolation+1e-9:
            return None
        result=last[1:4]+dt*last[4:7]
    else:
        a,b=entries[max(0,index-1)],entries[index]
        delta=max(1e-12,b[0]-a[0])
        fraction=(stamp-a[0])/delta
        dyaw=math.atan2(math.sin(b[3]-a[3]),math.cos(b[3]-a[3]))
        result=np.array([a[1]+fraction*(b[1]-a[1]),a[2]+fraction*(b[2]-a[2]),
                         a[3]+fraction*dyaw])
    result[2]=math.atan2(math.sin(result[2]),math.cos(result[2]))
    return result if np.isfinite(result).all() else None
