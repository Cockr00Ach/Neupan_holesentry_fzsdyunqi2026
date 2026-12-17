"""Conservative scalar limit inside an already computed component-wise safe box."""
import numpy as np


def preserve_direction(desired, constrained):
    desired=np.asarray(desired,dtype=float).reshape(2)
    constrained=np.asarray(constrained,dtype=float).reshape(2)
    if not np.isfinite(desired).all() or not np.isfinite(constrained).all():
        return np.zeros(2)
    moving=np.abs(desired)>1e-9
    if not moving.any():return np.zeros(2)
    scale=float(np.clip(np.min(constrained[moving]/desired[moving]),0.,1.))
    return desired*scale


def limit_nearby_side_velocity(velocity, position, path, obstacle_xy, reach, max_lateral):
    """Cap cross-track speed near a side obstacle by scaling the safe command."""
    segments = np.diff(path, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    valid = lengths > 1e-6
    if not np.any(valid):
        return velocity
    segments, lengths = segments[valid], lengths[valid]
    tangents = segments / lengths[:, None]
    relative = position - path[:-1][valid]
    projections = np.clip(np.sum(relative * tangents, axis=1), 0., lengths)
    offsets = relative - projections[:, None] * tangents
    tangent = tangents[np.argmin(np.sum(offsets**2, axis=1))]
    normal = np.array([-tangent[1], tangent[0]])
    lateral_speed = abs(float(velocity @ normal))
    if lateral_speed <= max_lateral:
        return velocity

    relative_hits = obstacle_xy - position[:, None]
    side = np.abs(normal @ relative_hits) > np.abs(tangent @ relative_hits)
    nearby = np.sum(relative_hits**2, axis=0) <= reach**2
    if not np.any(side & nearby):
        return velocity
    # Scaling toward zero keeps the direction and cannot undo guard braking.
    return velocity * (max_lateral / lateral_speed)
