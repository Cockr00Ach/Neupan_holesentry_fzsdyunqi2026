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
    plane = np.zeros(3)
    if len(seeds) >= 16:
        # One seed per XY voxel avoids a single dense patch dominating support.
        _, indices = np.unique(np.floor(seeds[:, :2]/.10), axis=0, return_index=True)
        seeds = seeds[indices]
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
    result = pts.copy()
    result[:, 2] -= np.column_stack([pts[:, :2], np.ones(len(pts))])@plane
    return result, plane
