"""Small, ROS-free 3-D ground classifier for measured, body-centred scans.

Keep unknown regions unknown. A local floor fit never carves projected rays,
and a low obstacle remains an obstacle above the configured clearance.
"""
import numpy as np
from collections import deque
from scipy.spatial import cKDTree


def ground_relative(points, *, tolerance=.025, max_slope=.08, diagnostics=False):
    """Return points with local floor height removed and a diagnostic plane.

    Seed only near the ground under this chassis; reject a raised tabletop as
    a floor. RANSAC prevents vertical wall density biasing the least squares.
    This is a local gentle-slope model, not a ramp traversal decision.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    r = np.linalg.norm(pts[:, :2], axis=1)
    seeds = pts[(r >= .5) & (r <= 5.) & (np.abs(pts[:, 2]) <= .12)]
    original_seeds = seeds.copy()
    plane = np.zeros(3)
    fitted = False
    if len(seeds) >= 16:
        # Use the lower envelope, never the first return in packet order.
        # A wall foot/low curb can share an XY voxel with measured floor;
        # taking an arbitrary high return raises the fitted floor and erases
        # genuine low obstacles. Deterministic tie breaks also stabilize RANSAC.
        keys = np.floor(seeds[:, :2]/.10).astype(np.int64)
        order = np.lexsort((seeds[:,1], seeds[:,0], seeds[:,2], keys[:,1], keys[:,0]))
        _, indices = np.unique(keys[order], axis=0, return_index=True)
        seeds = seeds[order[indices]]
        design = np.column_stack([seeds[:, :2], np.ones(len(seeds))])
        best = np.zeros(len(seeds), dtype=bool)
        rng = np.random.default_rng(20261204)
        if len(seeds) >= 16:
            for _ in range(40):
                selected = rng.choice(len(seeds), 3, replace=False)
                if abs(np.linalg.det(design[selected])) < 1e-6:
                    continue
                fit = np.linalg.solve(design[selected], seeds[selected, 2])
                if np.linalg.norm(fit[:2]) > max_slope or abs(fit[2]) > .04:
                    continue
                inside = np.abs(design@fit-seeds[:, 2]) <= tolerance
                if inside.sum() > best.sum(): best = inside
            if best.sum() >= 16 and np.all(np.ptp(seeds[best, :2], axis=0) >= .5):
                fit = np.linalg.lstsq(design[best], seeds[best, 2], rcond=None)[0]
                if np.linalg.norm(fit[:2]) <= max_slope and abs(fit[2]) <= .04:
                    plane = fit
                    fitted = True
                    # Minima are a robust proposal against higher echoes, but
                    # are biased down in a noisy dense floor. Refine only its
                    # nearby measured inliers, with equal total XY-cell weight.
                    original_design=np.column_stack([original_seeds[:,:2],np.ones(len(original_seeds))])
                    close=np.abs(original_design@plane-original_seeds[:,2])<=tolerance
                    if close.sum()>=16:
                        _,inverse,counts=np.unique(np.floor(original_seeds[close,:2]/.10),
                            axis=0,return_inverse=True,return_counts=True)
                        weights=1./np.sqrt(counts[inverse])
                        refined=np.linalg.lstsq(original_design[close]*weights[:,None],
                            original_seeds[close,2]*weights,rcond=None)[0]
                        if np.linalg.norm(refined[:2])<=max_slope and abs(refined[2])<=.04:
                            plane=refined
    result = pts.copy()
    result[:, 2] -= np.column_stack([pts[:, :2], np.ones(len(pts))])@plane
    if diagnostics:
        return result, plane, {'valid': fitted, 'seed_points': len(seeds)}
    return result, plane


class TerrainGroundFilter:
    """Pose-aligned short-lived terrain support for sparse MID360 scan packets.

    fzsd2025 terrain_analysis uses 0.5 s retention, 0.2 m cells and a local
    20th height percentile. Here the local estimate is anchored to a verified
    floor plane: a standalone platform/pole must never become its own floor.
    Only ground estimation uses the buffer; current collision returns remain
    unthinned and are never delayed waiting for repeated obstacle detections.
    """
    def __init__(self, decay=.5, resolution=.2, quantile=.2, max_slope=.08):
        self.decay, self.resolution, self.quantile = decay, resolution, quantile
        self.max_slope = max_slope
        self.scans = deque()
        self.last_stamp = None
        self.last_fit = None
        self.model = None

    def process(self, points, stamp, pose, base_z=0.):
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        x, y, yaw = pose
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        origin = np.array([x, y])
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.scans.clear()
            self.last_fit = self.model = None
        self.last_stamp = stamp
        while self.scans and self.scans[0][0] < stamp-self.decay:
            self.scans.popleft()

        # Bound estimator load independently from full-resolution hazard input.
        # Equal XY-cell weight prevents a dense nearby wall dominating the fit.
        radius = np.linalg.norm(pts[:, :2], axis=1)
        support = pts[np.isfinite(pts).all(axis=1) & (radius >= .5) & (radius <= 5.)
                      & (np.abs(pts[:, 2]) <= .5)]
        if len(support) and (not self.scans or stamp-self.scans[-1][0] >= .04):
            keys = np.floor(support/.05).astype(np.int64)
            _, index = np.unique(keys, axis=0, return_index=True)
            support = support[index].copy()
            support[:, :2] = support[:, :2] @ rotation.T+origin
            support[:, 2] += base_z
            self.scans.append((stamp, support))
        # Fit terrain at 10 Hz, transform that model at every scan timestamp.
        # Every current obstacle return still reaches the guard immediately.
        if self.last_fit is not None and 0 <= stamp-self.last_fit < .1:
            return self._apply(pts, stamp, rotation, origin, base_z)
        self.last_fit = stamp
        if self.scans:
            accumulated = np.vstack([row[1] for row in self.scans]).copy()
            accumulated[:, :2] = (accumulated[:, :2]-origin) @ rotation
            accumulated[:, 2] -= base_z
            _, index = np.unique(np.floor(accumulated/.05).astype(np.int64),
                                 axis=0, return_index=True)
            accumulated = accumulated[index]
        else:
            accumulated = np.empty((0, 3))
        relative, plane, status = ground_relative(accumulated,
            max_slope=self.max_slope, diagnostics=True)
        status.update(buffered_scans=len(self.scans), support_points=len(accumulated),
                      local_cells=0, mode='terrain')
        tree, offsets = None, None

        # Neighbourhood percentile is computed only from measured plane inliers,
        # not obstacle tops. Keep its correction within 2 cm so local estimation
        # cannot swallow a 5 cm step or promote an isolated raised surface.
        floor = relative[np.abs(relative[:, 2]) <= .02]
        if status['valid'] and len(floor):
            keys, inverse = np.unique(np.floor(floor[:, :2]/self.resolution).astype(np.int64),
                                      axis=0, return_inverse=True)
            # First aggregate a median per cell: repeated packets from one spot
            # must not outweigh the observed neighbouring ground footprint.
            order = np.lexsort((floor[:, 2], inverse))
            counts = np.bincount(inverse)
            starts = np.r_[0, np.cumsum(counts)[:-1]]
            medians = (floor[order[starts+(counts-1)//2], 2]
                       + floor[order[starts+counts//2], 2])*.5
            tree = cKDTree(keys)
            delta = np.array([(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1)])
            distance, index = tree.query((keys[:, None, :]+delta).reshape(-1, 2))
            distance, index = distance.reshape(-1, 9), index.reshape(-1, 9)
            measured = distance < .1
            values = np.sort(np.where(measured, medians[index], np.inf), axis=1)
            rank = (measured.sum(axis=1)-1)*self.quantile
            lo, hi = np.floor(rank).astype(int), np.ceil(rank).astype(int)
            rows = np.arange(len(keys))
            offsets = values[rows, lo]+(rank-lo)*(values[rows, hi]-values[rows, lo])
            supported = ((np.where(measured, counts[index], 0).sum(axis=1) >= 10)
                         & (measured.sum(axis=1) >= 3))
            offsets[~supported] = 0.
            status['local_cells'] = int(np.count_nonzero(offsets))
        self.model = (plane, rotation.copy(), origin.copy(), base_z, tree, offsets, status)
        return self._apply(pts, stamp, rotation, origin, base_z)

    def _apply(self, pts, stamp, rotation, origin, base_z):
        plane, reference_rotation, reference_origin, reference_z, tree, offsets, status = self.model
        # Re-express the cached plane/cell grid in the CURRENT level sensor
        # coordinates. Reusing body-frame slopes during yaw would tilt the floor.
        xy = (pts[:, :2] @ rotation.T+origin-reference_origin) @ reference_rotation
        relative_rotation = reference_rotation.T @ rotation
        translation = (origin-reference_origin) @ reference_rotation
        current_plane = np.r_[relative_rotation.T @ plane[:2],
                              plane[:2] @ translation+plane[2]+reference_z-base_z]
        result = pts.copy()
        result[:, 2] -= pts[:, :2] @ current_plane[:2]+current_plane[2]
        if tree is not None:
            distance, index = tree.query(np.floor(xy/self.resolution).astype(np.int64))
            measured = distance < .1
            result[measured, 2] -= offsets[index[measured]]
        return result, current_plane, dict(status, model_age=round(stamp-self.last_fit, 4))
