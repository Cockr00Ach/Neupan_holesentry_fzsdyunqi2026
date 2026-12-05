"""Small, ROS-free 3-D ground classifier for measured, body-centred scans.

Keep unknown regions unknown. A local floor fit never carves projected rays,
and a low obstacle remains an obstacle above the configured clearance.
"""
import numpy as np


def ground_relative(points, *, tolerance=.025, max_slope=.08):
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
    return result, plane
