"""Scan-time chassis SE(3), without depending on ROS message types."""
from bisect import bisect_right
import math

import numpy as np


def unit_quaternion(value):
    q = np.asarray(value,dtype=float).reshape(4)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(q).all() or norm < 1e-9:
        raise ValueError('invalid xyzw quaternion')
    return q/norm


def rotation_matrix(value):
    x,y,z,w = unit_quaternion(value)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def pose3d_at_time(history, stamp, max_extrapolation=.06):
    """Return (world xyz, xyzw) from [t,xyz,xyzw,body_v,body_omega].

    Interpolate position and shortest-arc orientation at the original scan
    timestamp. Only a bounded future interval may use body twist extrapolation.
    """
    if not history or not math.isfinite(stamp):
        return None
    entries = list(history)
    if stamp < entries[0][0]-1e-9:
        return None
    index = bisect_right([row[0] for row in entries],stamp)
    try:
        if index == len(entries):
            last = np.asarray(entries[-1],dtype=float)
            dt = stamp-last[0]
            if dt > max_extrapolation+1e-9 or not np.isfinite(last).all():
                return None
            q = unit_quaternion(last[4:8])
            position = last[1:4]+rotation_matrix(q)@last[8:11]*dt
            omega = last[11:14]
            speed = float(np.linalg.norm(omega))
            if speed > 1e-12:
                angle = speed*dt
                v,s = omega/speed*math.sin(angle/2.),math.cos(angle/2.)
                xyz = q[3]*v+s*q[:3]+np.cross(q[:3],v)
                q = unit_quaternion(np.r_[xyz,q[3]*s-float(q[:3]@v)])
        else:
            a,b = np.asarray(entries[max(0,index-1)],dtype=float),np.asarray(entries[index],dtype=float)
            fraction = (stamp-a[0])/max(1e-12,b[0]-a[0])
            position = a[1:4]+fraction*(b[1:4]-a[1:4])
            qa,qb = unit_quaternion(a[4:8]),unit_quaternion(b[4:8])
            dot = float(qa@qb)
            if dot < 0.:
                qb,dot = -qb,-dot
            if dot > .9995:
                q = unit_quaternion(qa+fraction*(qb-qa))
            else:
                angle = math.acos(float(np.clip(dot,-1.,1.)))
                q = (math.sin((1.-fraction)*angle)*qa+math.sin(fraction*angle)*qb)/math.sin(angle)
        return (position,q) if np.isfinite(np.r_[position,q]).all() else None
    except (ValueError,IndexError,TypeError):
        return None


def sensor_points_in_world(points, position, quaternion, sensor_offset=(0.,0.,.43)):
    """Apply the actual sensor origin, including its .03m local pose."""
    points = np.asarray(points,dtype=float).reshape(-1,3)
    return (points+np.asarray(sensor_offset))@rotation_matrix(quaternion).T+np.asarray(position)
