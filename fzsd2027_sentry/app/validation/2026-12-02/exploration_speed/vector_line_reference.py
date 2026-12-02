"""Frozen pre-optimization supercover implementation for differential regression."""
import numpy as np

def vector_line_clear(self, a, b, mask=None):
    """Supercover traversal checks every crossed cell and both corner cells."""
    begin, end = self._grid_float(a), self._grid_float(b)
    mask = self.navigation if mask is None else mask
    cell, target = np.floor(begin).astype(int), np.floor(end).astype(int)
    delta = end-begin
    step = np.sign(delta).astype(int)
    crossing = np.full(2, np.inf)
    stride = np.full(2, np.inf)
    for axis in (0, 1):
        if abs(delta[axis]) > 1e-12:
            boundary = cell[axis]+(1 if step[axis] > 0 else 0)
            crossing[axis] = (boundary-begin[axis])/delta[axis]
            stride[axis] = abs(1./delta[axis])
    for _ in range(self.width+self.height+4):
        if not self._inside(cell) or not mask[cell[1], cell[0]]:
            return False
        if np.array_equal(cell, target):
            return True
        next_crossing = float(np.min(crossing))
        if next_crossing >= 1.-1e-10:
            # A negative-axis corner crossing at t=1 can enter a cell
            # beyond floor(end), then march forever past the goal. Check
            # the closed endpoint and any cells touched there, but never
            # advance the traversal beyond the segment's final parameter.
            touched = [target]
            axes = [axis for axis in (0,1) if crossing[axis] <= 1.+1e-10]
            for subset in range(1,1<<len(axes)):
                neighbor = cell.copy()
                for bit,axis in enumerate(axes):
                    if subset & (1<<bit):
                        neighbor[axis] += step[axis]
                touched.append(neighbor)
            return all(self._inside(c) and mask[c[1],c[0]] for c in touched)
        if abs(crossing[0]-crossing[1]) < 1e-10:
            for neighbor in ((cell[0]+step[0], cell[1]), (cell[0], cell[1]+step[1])):
                if not self._inside(neighbor) or not mask[neighbor[1], neighbor[0]]:
                    return False
            cell += step
            crossing += stride
        else:
            axis = int(np.argmin(crossing))
            cell[axis] += step[axis]
            crossing[axis] += stride[axis]
    return False
