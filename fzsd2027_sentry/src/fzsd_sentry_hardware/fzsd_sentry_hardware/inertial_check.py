"""Bound estimated orientation change by independent raw gyro angular travel.

This does not fuse heading, invent MCU yaw, or correct a drifting pose. Gross
disagreement is a fault; missing time coverage is an unavailable check.
"""
from collections import deque
import math
import numpy as np
from scipy.spatial.transform import Rotation


class InertialRotationCheck:
    def __init__(self, window=.5, tolerance=.25, max_gap=.05):
        self.window, self.tolerance, self.max_gap = window, tolerance, max_gap
        self.imu, self.poses = deque(maxlen=2000), deque(maxlen=256)
        self.fault = None

    def add(self, stamp, angular):
        angular = np.asarray(angular, dtype=float)
        if not math.isfinite(stamp) or stamp <= 0 or angular.shape != (3,) or not np.isfinite(angular).all():
            return False
        if self.imu and stamp < self.imu[-1][0]:
            self.imu.clear(); self.poses.clear()
        if self.imu and stamp == self.imu[-1][0]:
            self.imu.pop()
        self.imu.append((stamp, float(np.linalg.norm(angular))))
        while self.imu and self.imu[0][0] < stamp-3.:
            self.imu.popleft()
        return True

    def observe(self, stamp, rotation):
        if self.fault:
            return self.fault
        if self.poses and stamp < self.poses[-1][0]:
            self.poses.clear()
        if self.poses and stamp == self.poses[-1][0]:
            self.poses.pop()
        self.poses.append((stamp, np.asarray(rotation).copy()))
        while len(self.poses)>1 and self.poses[1][0] <= stamp-self.window:
            self.poses.popleft()
        then, old = self.poses[0]
        if stamp-then < self.window-1e-6:
            return 'waiting_for_inertial_window'
        # Include samples bracketing both ends, never treat absent gyro as zero.
        rows=list(self.imu)
        before=[i for i,p in enumerate(rows) if p[0]<=then]
        after=[i for i,p in enumerate(rows) if p[0]>=stamp]
        if not before or not after:
            return 'waiting_for_raw_imu_coverage'
        rows=rows[before[-1]:after[0]+1]
        if any(b[0]-a[0]>self.max_gap for a,b in zip(rows,rows[1:])):
            return 'raw_imu_gap'
        travel=0.
        for a,b in zip(rows,rows[1:]):
            dt=max(0.,min(stamp,b[0])-max(then,a[0]))
            # Max-endpoint bound rather than assuming a constant yaw axis.
            travel+=dt*max(a[1],b[1])
        angle=float(np.linalg.norm(Rotation.from_matrix(old.T@rotation).as_rotvec()))
        if angle > travel+self.tolerance+.05*(stamp-then):
            self.fault='lio_rotation_disagrees_with_raw_imu'
            return self.fault
        return None
