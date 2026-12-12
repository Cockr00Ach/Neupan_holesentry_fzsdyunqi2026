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
