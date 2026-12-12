#!/usr/bin/env python3
"""
global_planner.py -- lightweight weighted global path planner on a static occupancy map.

Reads a map_server-format ``.pgm/.yaml`` pair, inflates obstacles by the robot
footprint, and runs 8-neighbour weighted shortest path to produce an obstacle-free reference path.
The result is a list of world-frame waypoints ``[x, y, yaw]`` that NeuPAN consumes
via ``neupan.update_initial_path_from_waypoints``.

This module has no ROS dependency, so it can be unit-tested standalone and reused
directly from ``neupan_ros2_bridge``.

Map conventions (map_server):
  - ``.yaml`` holds ``image`` (pgm path), ``resolution``, ``origin`` [x, y, yaw],
    ``negate``, ``occupied_thresh``, ``free_thresh``.
  - Occupancy is derived from the PGM pixel value. With ``negate: 0`` (the default),
    a black pixel (0) is occupied and a white pixel (254) is free.
  - ``world = origin + (grid + 0.5) * resolution``.
"""

import os
from math import sqrt, atan2

import numpy as np

try:
    from PIL import Image
except ImportError:  # pragma: no cover - PIL is a soft dependency for this module only
    Image = None

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

try:
    from scipy import ndimage
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
except ImportError:  # pragma: no cover
    ndimage = None


class GlobalPlanner:
    """Static-map shortest-path planner producing world-frame reference waypoints."""

    def __init__(self, map_yaml_path, inflation_radius=0.4, downsample_interval=0.2, preferred_clearance=0.0,
                 unknown_is_obstacle=True):
        """
        Args:
            map_yaml_path: str, absolute path to the map_server ``.yaml`` file.
            inflation_radius: float, metres to inflate obstacles by (robot radius + margin).
            downsample_interval: float, minimum spacing (m) between output waypoints.
            unknown_is_obstacle: block unknown cells when True; otherwise only
                confirmed occupied cells constrain the route and inflation.
        """
        if Image is None or yaml is None or ndimage is None:
            raise ImportError(
                "global_planner requires PIL, PyYAML and scipy; install them before use."
            )

        self.map_yaml_path = map_yaml_path
        self.inflation_radius = inflation_radius
        self.preferred_clearance = max(float(inflation_radius),float(preferred_clearance))
        self.downsample_interval = downsample_interval
        self.guard_map_boundary = True
        self.unknown_is_obstacle = bool(unknown_is_obstacle)

        self._load_map(map_yaml_path)
        self.obstacle = self._build_occupancy()
        self.distance = ndimage.distance_transform_edt(~self.obstacle) * self.resolution
        self.inflated = self._inflate(self.obstacle)
        boundary = self.obstacle & ~ndimage.binary_erosion(self.obstacle)
        # A sparse boundary, not occupied cell interiors: a 2D map is a known
        # horizontal collision constraint even when the laser only hits a wall high up.
        rows, cols = np.nonzero(boundary)
        stride = max(1, int(round(.15 / self.resolution)))
        _, keep = np.unique(np.column_stack([rows // stride, cols // stride]),
                            axis=0, return_index=True)
        self.surface_xy = np.column_stack([
            self.origin[0] + (cols[keep] + .5) * self.resolution,
            self.origin[1] + (self.height - rows[keep] - .5) * self.resolution])

    @classmethod
    def from_obstacle_mask(cls, occupied_world_rows, resolution, origin,
                           inflation_radius=0., downsample_interval=.2):
        """Build an observed-obstacle velocity guard without reading a map.

        Input is an explicit boolean/binary hit mask, with row zero at the
        lowest world y (LocalGrid/OccupancyGrid convention). Zero means no
        recent hit, including unobserved space; it is never made an obstacle.
        This rolling observation window has no physical boundary walls. Keep
        this object separate from the saved-map route planner.
        """
        if ndimage is None:
            raise ImportError('live obstacle guards require scipy')
        mask = np.asarray(occupied_world_rows)
        if mask.ndim != 2 or not mask.size or not np.isin(mask,(0,1)).all():
            raise ValueError('occupied mask must be a nonempty boolean/binary 2-D grid')
        resolution,inflation_radius,downsample_interval = map(float,
            (resolution,inflation_radius,downsample_interval))
        origin = np.asarray(origin,dtype=float)
        if (origin.shape != (2,) or not np.isfinite(origin).all()
                or not np.isfinite([resolution,inflation_radius,downsample_interval]).all()
                or resolution <= 0. or inflation_radius < 0. or downsample_interval <= 0.):
            raise ValueError('invalid live obstacle grid geometry')
        guard = cls.__new__(cls)
        guard.map_yaml_path = guard.map_image_path = None
        guard.resolution,guard.origin = resolution,origin.copy()
        guard.inflation_radius,guard.downsample_interval = inflation_radius,downsample_interval
        guard.negate,guard.occupied_thresh,guard.free_thresh = 0,.65,.196
        guard.height,guard.width = mask.shape
        guard.obstacle = np.asarray(mask[::-1],dtype=bool).copy()
        guard.guard_map_boundary = False
        guard.pixel = np.where(guard.obstacle,0,254).astype(np.uint8)
        if np.any(guard.obstacle):
            guard.distance = ndimage.distance_transform_edt(~guard.obstacle)*resolution
        else:
            guard.distance = np.full(mask.shape,np.inf)
        guard.inflated = guard.obstacle | (guard.distance <= inflation_radius+resolution/sqrt(2.))
        boundary = guard.obstacle & ~ndimage.binary_erosion(guard.obstacle)
        rows,cols = np.nonzero(boundary)
        guard.surface_xy = np.column_stack([
            origin[0]+(cols+.5)*resolution,
            origin[1]+(guard.height-rows-.5)*resolution])
        return guard

    @classmethod
    def from_occupancy_grid(cls, cells, resolution, origin, inflation_radius=.3,
                            preferred_clearance=0., downsample_interval=.35,
                            unknown_is_obstacle=True, source='live:/neupan_map'):
        """Plan on the current map without saving/reloading an intermediate PGM.

        Input rows run south to north, with -1 unknown and 0..100 occupancy.
        Unknown semantics remain visible even when navigation permits traversal.
        """
        cells = np.asarray(cells)
        if (cells.ndim != 2 or not cells.size or not np.isfinite(cells).all()
                or np.any((cells < -1) | (cells > 100))):
            raise ValueError('invalid OccupancyGrid cells')
        occupied = ((cells >= (19.6 if unknown_is_obstacle else 65))
                    | ((cells < 0) & bool(unknown_is_obstacle)))
        planner = cls.from_obstacle_mask(occupied, resolution, origin,
                                         inflation_radius, downsample_interval)
        planner.map_yaml_path = source
        planner.guard_map_boundary = True
        planner.unknown_is_obstacle = bool(unknown_is_obstacle)
        planner.preferred_clearance = max(float(inflation_radius), float(preferred_clearance))
        pixel = np.rint((1. - np.clip(cells, 0, 100)/100.)*254).astype(np.uint8)
        pixel[cells < 0] = 205
        planner.pixel = pixel[::-1].copy()
        return planner

    def nearby_surface(self, center_xy, radius=5.0, height=.25):
        points = self.surface_xy[np.linalg.norm(self.surface_xy - center_xy, axis=1) < radius]
        return np.vstack([points.T, np.full(len(points), height)])

    def expand_unknown_points(self, cloud, padding=.25, max_height=.70, z_robot=.25):
        """Retain the 3-D scan and pad only low obstacles absent from the PGM.

        A point is unknown to this map when its occupied-cell distance exceeds
        .20 m.  Only finite points at heights .10..``max_height`` are expanded;
        XY representatives from .12 m voxels receive eight horizontal offsets.
        Virtual points sit at the robot-box centre height so high sensor returns
        cannot hide a chassis obstacle.  Out-of-map/nonfinite points are retained
        verbatim but are not classified or expanded.  No map or input is mutated.
        """
        if cloud is None:
            return None
        points = np.asarray(cloud)
        if points.ndim != 2 or points.shape[0] != 3:
            raise ValueError('cloud must have shape (3, N)')
        padding, max_height, z_robot = map(float,(padding,max_height,z_robot))
        if not np.isfinite([padding,max_height,z_robot]).all():
            raise ValueError('padding and heights must be finite')
        if points.shape[1] == 0 or padding <= 0. or max_height < .10:
            return points.copy()
        eligible = np.flatnonzero(np.isfinite(points).all(axis=0)
                                  & (points[2] >= .10) & (points[2] <= max_height))
        if not len(eligible):
            return points.copy()
        xy = points[:2,eligible].T
        cells = np.floor((xy-self.origin)/self.resolution).astype(np.int64)
        inside = ((cells[:,0] >= 0) & (cells[:,0] < self.width)
                  & (cells[:,1] >= 0) & (cells[:,1] < self.height))
        xy, cells = xy[inside], cells[inside]
        if not len(xy):
            return points.copy()
        unknown = self.distance[self.height-1-cells[:,1],cells[:,0]] > .20
        xy = xy[unknown]
        if not len(xy):
            return points.copy()
        _, indices = np.unique(np.floor(xy/.12).astype(np.int64),axis=0,return_index=True)
        representatives = xy[np.sort(indices)]
        angles = np.arange(8)*np.pi/4.
        offsets = padding*np.column_stack([np.cos(angles),np.sin(angles)])
        expanded_xy = (representatives[:,None,:]+offsets[None,:,:]).reshape(-1,2)
        virtual = np.vstack([expanded_xy.T,np.full(len(expanded_xy),z_robot)])
        return np.hstack([points,virtual])

    def constrain_velocity(self, center_xy, world_velocity, measured_world_velocity=None,
                           footprint_radius=sqrt(.3 ** 2 + .25 ** 2) + .08,
                           reaction_time=.15, braking_acceleration=1.5):
        """Limit only velocity components approaching represented obstacles.

        Inputs and the returned two-vector are in the map/world frame.  This is
        a final command constraint: call it after command smoothing, then copy
        its result back into the smoother state.  ``braking_acceleration`` is a
        conservative available deceleration, not a requested motor acceleration.

        Exposed pixel faces provide stable normals without an EDT gradient.
        Every wall/corner face inside the braking sweep contributes a component
        bound.  Finite-face sweep checks preserve motion parallel to a long wall.
        Saved-map instances include map boundaries. Observed-only rolling
        masks intentionally omit those boundaries and retain unobserved space.
        """
        center = np.asarray(center_xy, dtype=float).reshape(2)
        desired = np.asarray(world_velocity, dtype=float).reshape(2)
        measured = (np.zeros(2) if measured_world_velocity is None
                    else np.asarray(measured_world_velocity, dtype=float).reshape(2))
        if not np.isfinite(np.r_[center, desired, measured]).all():
            return np.zeros(2)
        radius = max(0., float(footprint_radius))
        delay = max(0., float(reaction_time))
        brake = max(1e-6, float(braking_acceleration))
        lower = self.origin
        upper = self.origin + self.resolution * np.array([self.width, self.height])
        boundary_walls = getattr(self,'guard_map_boundary',True)
        if boundary_walls and (np.any(center <= lower) or np.any(center >= upper)):
            return np.zeros(2)
        center_cell = self.world_to_grid(center)
        if self._in_bounds(*center_cell) and self._is_obstacle(*center_cell,self.obstacle):
            return np.zeros(2)

        speed = max(float(np.linalg.norm(desired)), float(np.linalg.norm(measured)))
        reach = radius + speed * delay + speed * speed / (2. * brake) + self.resolution
        lo = np.floor((center - reach - lower) / self.resolution).astype(int)
        hi = np.floor((center + reach - lower) / self.resolution).astype(int) + 1
        x0, x1 = max(0, lo[0]), min(self.width, hi[0])
        row0, row1 = max(0, self.height-hi[1]), min(self.height, self.height-lo[1])
        rows, cols = np.nonzero(self.obstacle[row0:row1, x0:x1])
        cell_lo = np.column_stack([
            lower[0] + (cols + x0) * self.resolution,
            lower[1] + (self.height - (rows + row0) - 1) * self.resolution])

        # Every exposed pixel face is checked independently: a nearby side wall
        # cannot hide the second wall of a corner.  Normals are cardinal and can
        # therefore be merged into four scalar component bounds.
        rr, cc = rows + row0, cols + x0
        starts, ends, face_normals = [], [], []
        for dr, dc, offset, tangent, normal in [
                (0, -1, (0., 0.), (0., 1.), (-1., 0.)),
                (0, 1, (1., 0.), (0., 1.), (1., 0.)),
                (1, 0, (0., 0.), (1., 0.), (0., -1.)),
                (-1, 0, (0., 1.), (1., 0.), (0., 1.))]:
            nr, nc = rr + dr, cc + dc
            valid = (nr >= 0) & (nr < self.height) & (nc >= 0) & (nc < self.width)
            exposed = np.zeros(len(rr),dtype=bool) if boundary_walls else ~valid
            exposed[valid] = ~self.obstacle[nr[valid], nc[valid]]
            start = cell_lo[exposed] + self.resolution * np.asarray(offset)
            starts.extend(start)
            ends.extend(start + self.resolution * np.asarray(tangent))
            face_normals.extend([normal] * len(start))
        if boundary_walls:
            # A saved map ends at a known navigation limit. A rolling lidar
            # window merely ends where observations stop; that is not a wall.
            starts.extend([(lower[0], lower[1]), (upper[0], lower[1]),
                           (lower[0], lower[1]), (lower[0], upper[1])])
            ends.extend([(lower[0], upper[1]), (upper[0], upper[1]),
                         (upper[0], lower[1]), (upper[0], upper[1])])
            face_normals.extend([(1., 0.), (-1., 0.), (0., 1.), (0., -1.)])
        if not starts:
            return desired.copy()
        starts, ends, normals = map(np.asarray, (starts, ends, face_normals))
        face_vector = ends - starts
        face_squared = np.sum(face_vector ** 2, axis=1)
        signed = np.sum(normals * (center - starts), axis=1)
        visible = signed >= -1e-9
        clearance = np.maximum(0., signed - radius)
        incoming = np.maximum(0., -normals @ measured)
        proposed = np.maximum(0., -normals @ desired)
        ratio = np.maximum(incoming, proposed) / max(speed, 1e-9)
        normal_brake = brake * np.maximum(1e-6, ratio)
        caps = np.sqrt((normal_brake * delay) ** 2 + 2. * normal_brake * clearance) - normal_brake * delay
        # During the reaction interval an already queued command may still
        # accelerate the chassis.  Budget for the greater of measured and
        # requested approach speeds, rather than assuming measured speed stays
        # constant while a newly reduced command is travelling to the actuator.
        reaction_speed = np.maximum(incoming, proposed)
        caps = np.minimum(caps, np.sqrt(2. * normal_brake * np.maximum(0., clearance - reaction_speed * delay)))
        caps[incoming * delay + incoming ** 2 / (2. * normal_brake) > clearance + 1e-8] = 0.

        def sweep_faces(motion):
            # Exact segment-to-segment distance between the braking ray and
            # each finite exposed face.  Finite faces avoid invented infinite
            # walls when passing the end of an obstacle.
            magnitude = float(np.linalg.norm(motion))
            ray = motion * (delay + magnitude / (2. * brake))
            ray_squared = float(np.dot(ray, ray))
            endpoint = center + ray
            distances = []
            for point in (center, endpoint):
                along = np.clip(np.sum((point-starts) * face_vector, axis=1) / face_squared, 0., 1.)
                distances.append(np.sum((point-starts-along[:, None]*face_vector) ** 2, axis=1))
            if ray_squared > 1e-12:
                for points in (starts, ends):
                    along = np.clip((points-center) @ ray / ray_squared, 0., 1.)
                    distances.append(np.sum((points-center-along[:, None]*ray) ** 2, axis=1))
                denominator = normals @ ray
                crossing = np.divide(-signed, denominator, out=np.full_like(signed, -1.), where=np.abs(denominator) > 1e-12)
                point = center + crossing[:, None] * ray
                along = np.sum((point-starts) * face_vector, axis=1) / face_squared
                intersects = (crossing >= 0.) & (crossing <= 1.) & (along >= 0.) & (along <= 1.)
                distances.append(np.where(intersects, 0., np.inf))
            return visible & (np.minimum.reduce(distances) < (radius+self.resolution*.5) ** 2)

        active = sweep_faces(measured)
        safe = desired.copy()
        for _ in range(4):
            active |= sweep_faces(safe)
            previous = safe.copy()
            for axis in (0, 1):
                positive = active & (normals[:, axis] > .5)
                negative = active & (normals[:, axis] < -.5)
                minimum = -float(np.min(caps[positive])) if np.any(positive) else -np.inf
                maximum = float(np.min(caps[negative])) if np.any(negative) else np.inf
                safe[axis] = np.clip(safe[axis], minimum, maximum)
            if np.linalg.norm(safe-previous) < 1e-9:
                return safe
        return safe

    # ------------------------------------------------------------------ #
    # Map loading
    # ------------------------------------------------------------------ #
    def _load_map(self, map_yaml_path):
        with open(map_yaml_path, "r") as f:
            cfg = yaml.safe_load(f)

        self.resolution = float(cfg["resolution"])
        self.origin = np.array(cfg["origin"][:2], dtype=float)
        self.negate = int(cfg.get("negate", 0))
        self.occupied_thresh = float(cfg.get("occupied_thresh", 0.65))
        self.free_thresh = float(cfg.get("free_thresh", 0.196))

        image_rel = cfg["image"]
        if not os.path.isabs(image_rel):
            image_rel = os.path.join(os.path.dirname(map_yaml_path), image_rel)
        self.map_image_path = image_rel

        img = np.array(Image.open(image_rel)).astype(np.uint8)
        self.height, self.width = img.shape
        self.pixel = img

    def _build_occupancy(self):
        """Return a boolean grid: True = occupied (untraversable)."""
        pixel = self.pixel.astype(np.float64) / 255.0
        if self.negate:
            occ = pixel
        else:
            occ = 1.0 - pixel
        # Keep source map semantics intact; navigation may explicitly allow
        # unknown ground while retaining inflation around confirmed obstacles.
        if getattr(self, 'unknown_is_obstacle', True):
            return occ >= self.free_thresh
        return occ >= self.occupied_thresh

    def _inflate(self, obstacle):
        """Inflate occupied cells by ``inflation_radius`` using the Euclidean distance transform."""
        # EDT measures occupied-cell centres. Occupancy represents the whole
        # cell: include its half diagonal so a .55m gap cannot admit a .60m body.
        dist = ndimage.distance_transform_edt(~obstacle)*self.resolution
        return obstacle | (dist <= self.inflation_radius+self.resolution/sqrt(2.))

    # ------------------------------------------------------------------ #
    # Coordinate helpers
    # ------------------------------------------------------------------ #
    def world_to_grid(self, xy):
        """world (x, y) -> grid (gx, gy); gy increases with world y."""
        x, y = xy
        gx = int(np.floor((x - self.origin[0]) / self.resolution))
        gy = int(np.floor((y - self.origin[1]) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx, gy):
        """grid (gx, gy) -> world (x, y) at cell centre."""
        x = self.origin[0] + (gx + 0.5) * self.resolution
        y = self.origin[1] + (gy + 0.5) * self.resolution
        return x, y

    def _in_bounds(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.height

    def _is_obstacle(self, gx, gy, grid):
        if not self._in_bounds(gx, gy):
            return True  # out of map = untraversable
        # image row 0 is the top (largest world y)
        return bool(grid[self.height - 1 - gy, gx])

    def nearest_free(self, gx, gy, grid=None):
        """Snap an occupied/out-of-bounds cell to the nearest free cell (expanding ring)."""
        grid = self.inflated if grid is None else grid
        if self._in_bounds(gx, gy) and not self._is_obstacle(gx, gy, grid):
            return gx, gy
        for radius in range(1, max(self.width, self.height)):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if max(abs(dx), abs(dy)) != radius:
                        continue
                    nx, ny = gx + dx, gy + dy
                    if self._in_bounds(nx, ny) and not self._is_obstacle(nx, ny, grid):
                        return nx, ny
        return None

    # ------------------------------------------------------------------ #
    # Grid search
    # ------------------------------------------------------------------ #
    def _grid_search(self, start, goal, grid, distance=None):
        """Compiled weighted shortest path; diagonal moves cannot cut corners.

        The old Python heap search took over a second on 800x600 maps. Keep
        the same 8-neighbour clearance objective, but build edges in NumPy and
        search in SciPy's C implementation. No extra dependency or ROS node.
        """
        if start==goal:return [start]
        if self._is_obstacle(*start,grid) or self._is_obstacle(*goal,grid):return None
        height,width=grid.shape
        ids=np.arange(height*width,dtype=np.int32).reshape(height,width)
        free=~grid
        field=self.distance if distance is None else distance
        comfort=getattr(self,'preferred_clearance',self.inflation_radius)
        penalty=2.*np.maximum(0.,(comfort-field)/max(comfort,.01))**2
        # The safest line inside a real narrow passage is still narrow. Do not
        # repeatedly charge its full single-wall penalty along the entire
        # passage, which otherwise favours a much longer outside detour. Local
        # clearance ridges retain a small preference for space; wall edges and
        # obstacle corners keep the normal penalty. The hard mask is unchanged.
        ridge=free & (field>=ndimage.maximum_filter(field,size=3)-1e-10)
        penalty[ridge]*=.25
        cost=1.+penalty
        sources=[];targets=[];weights=[]
        # One edge per unordered pair; symmetric costs, directed=False below.
        for dy,dx in [(0,1),(1,0),(1,1),(1,-1)]:
            ya,yb=slice(0,height-dy),slice(dy,height)
            xa=slice(max(0,-dx),min(width,width-dx))
            xb=slice(max(0,dx),min(width,width+dx))
            valid=free[ya,xa]&free[yb,xb]
            if dy and dx:valid&=free[ya,xb]&free[yb,xa]
            sources.append(ids[ya,xa][valid]);targets.append(ids[yb,xb][valid])
            weights.append((cost[ya,xa][valid]+cost[yb,xb][valid])*(sqrt(dx*dx+dy*dy)/2.))
        graph=csr_matrix((np.concatenate(weights),(np.concatenate(sources),np.concatenate(targets))),
                         shape=(height*width,height*width))
        first=int(ids[height-1-start[1],start[0]])
        last=int(ids[height-1-goal[1],goal[0]])
        costs,predecessor=dijkstra(graph,directed=False,indices=first,return_predecessors=True)
        if not np.isfinite(costs[last]):return None
        result=[];node=last
        while node!=first:
            result.append((node%width,height-1-node//width));node=int(predecessor[node])
            if node<0:return None
        result.append(start)
        return result[::-1]

    def segment_free(self, a, b, margin=0.0, distance=None):
        """Check the entire segment at half-cell spacing, including map bounds."""
        a, b = np.asarray(a)[:2], np.asarray(b)[:2]
        n = max(2, int(np.linalg.norm(b - a) / (self.resolution * 0.5)) + 2)
        xy = np.linspace(a, b, n)
        ij = np.floor((xy - self.origin) / self.resolution).astype(int)
        gx, gy = ij.T
        if np.any((gx < 0) | (gx >= self.width) | (gy < 0) | (gy >= self.height)):
            return False
        return bool(np.all((self.distance if distance is None else distance)[self.height - 1 - gy, gx]
                           > self.inflation_radius + margin + self.resolution/sqrt(2.)))

    def _smooth(self, points, distance=None, clearance=None):
        # String pulling removes the grid's 45-degree staircase.  The extra
        # clearance leaves room to round each bend without cutting a corner.
        margin=max(0.,float(clearance or self.inflation_radius)-self.inflation_radius)
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self.segment_free(points[i], points[j], max(.10,margin) if clearance is None else margin, distance):
                j -= 1
            out.append(points[j])
            i = j
        for _ in range(3):
            rounded = [out[0]]
            for a, b in zip(out[:-1], out[1:]):
                a, b = np.asarray(a), np.asarray(b)
                rounded.extend((0.75 * a + 0.25 * b, 0.25 * a + 0.75 * b))
            rounded.append(out[-1])
            if all(self.segment_free(a, b, margin=margin, distance=distance) for a, b in zip(rounded[:-1], rounded[1:])):
                out = rounded
            else:
                break
        # Uniform arc-length spacing is required by NeuPAN's reference sampler.
        out = np.asarray(out)
        arc_length = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(out, axis=0), axis=1))]
        if arc_length[-1] < 1e-8:
            return out[:1].tolist()
        arc = np.linspace(0.0, arc_length[-1], max(2, int(np.ceil(arc_length[-1] / self.downsample_interval)) + 1))
        result = np.column_stack([np.interp(arc, arc_length, out[:, k]) for k in range(2)])
        # Resampling also skips corners: validate the final continuous polyline.
        return result.tolist() if all(self.segment_free(a, b, margin=margin, distance=distance) for a, b in zip(result[:-1], result[1:])) else out.tolist()

    def _downsample(self, path, interval):
        """Keep points spaced >= interval (m) along the path."""
        if len(path) <= 2:
            return path
        kept = [path[0]]
        last = np.array(path[0], dtype=float)
        for p in path[1:-1]:
            pt = np.array(p, dtype=float)
            if np.linalg.norm(pt - last) >= interval:
                kept.append(p)
                last = pt
        kept.append(path[-1])
        return kept

    # ------------------------------------------------------------------ #
    # Public API
    # ------------------------------------------------------------------ #
    def fused_distance(self, extra_points):
        """Build an ephemeral distance field for a live-cloud detour."""
        if extra_points is None or not len(extra_points):
            return self.distance
        occupancy = self.obstacle.copy()
        xy = np.asarray(extra_points, dtype=float)[:, :2]
        xy = xy[np.isfinite(xy).all(axis=1)]
        ij = np.floor((xy - self.origin) / self.resolution).astype(int)
        gx, gy = ij.T
        valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        occupancy[self.height - 1 - gy[valid], gx[valid]] = True
        return ndimage.distance_transform_edt(~occupancy) * self.resolution

    def plan(self, start_xy, goal_xy, extra_points=None):
        """
        Compute an obstacle-free reference path between two world positions.

        Args:
            start_xy: (x, y) world start.
            goal_xy: (x, y) world goal.

        Returns:
            list of [x, y, yaw] world-frame waypoints, or None if no path exists.
            yaw is the direction toward the next waypoint.
        """
        grid = self.inflated
        distance = self.distance
        if extra_points is not None and len(extra_points):
            distance = self.fused_distance(extra_points)
            grid = distance <= self.inflation_radius+self.resolution/sqrt(2.)
        if not self.is_free(start_xy) or not self.is_free(goal_xy):
            return None
        start = self.world_to_grid(start_xy)
        goal = self.world_to_grid(goal_xy)
        if start is None or goal is None:
            return None

        if self._is_obstacle(*start, grid) or self._is_obstacle(*goal, grid):
            return None
        # Comfort is a soft traversal cost, never a second inflated footprint.
        # Search once; a useful narrow passage must not be rejected merely
        # because a much longer, wider detour also exists.
        grid = distance <= self.inflation_radius+self.resolution/sqrt(2.)
        grid_path=self._grid_search(start,goal,grid,distance)
        if grid_path is None:return None
        preferred=getattr(self,'preferred_clearance',self.inflation_radius)
        route_distance=distance
        selected_clearance=self.inflation_radius
        if preferred>self.inflation_radius:
            # Preserve the chosen centre line while simplifying: taper its
            # comfort to the clearance actually available at each route sample.
            route_mask=np.ones(distance.shape,dtype=bool)
            coords=np.asarray([(self.height-1-y,x) for x,y in grid_path])
            route_mask[coords[:,0],coords[:,1]]=False
            _,nearest=ndimage.distance_transform_edt(route_mask,return_indices=True)
            local=distance[nearest[0],nearest[1]]
            required=np.maximum(self.inflation_radius,np.minimum(preferred,local-.75*self.resolution))
            yy,xx=np.indices(distance.shape)
            endpoint=np.minimum(np.hypot(xx-start[0],yy-(self.height-1-start[1])),
                                np.hypot(xx-goal[0],yy-(self.height-1-goal[1])))*self.resolution
            required=np.minimum(required,self.inflation_radius+endpoint)
            route_distance=distance-required+self.inflation_radius
            selected_clearance=float(np.min(required[coords[:,0],coords[:,1]]))
        waypoints = [self.grid_to_world(gx, gy) for gx, gy in grid_path]
        waypoints[0]=list(start_xy);waypoints[-1]=list(goal_xy)
        waypoints = self._smooth(waypoints,route_distance,
            clearance=(self.inflation_radius if route_distance is not distance else None))
        self.route_distance=route_distance
        self.last_route_clearance=selected_clearance

        # assign yaw as the direction toward the next waypoint
        result = []
        for i in range(len(waypoints)):
            x, y = waypoints[i]
            if i < len(waypoints) - 1:
                nx, ny = waypoints[i + 1]
                yaw = atan2(ny - y, nx - x)
            else:
                yaw = result[-1][2] if result else 0.0
            result.append([x, y, yaw])
        return result

    def is_free(self, xy):
        """True if the world position lies on an inflated-free cell."""
        gx, gy = self.world_to_grid(xy)
        return self._in_bounds(gx, gy) and not self._is_obstacle(gx, gy, self.inflated)


if __name__ == "__main__":
    # quick smoke test: plan across the rmul_2025 simulation map
    import sys

    default_map = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "..", "..", "..",
        "src", "fzsd2026_sentry_nav", "pb2025_nav_bringup",
        "map", "simulation", "rmul_2025.yaml",
    )
    map_path = sys.argv[1] if len(sys.argv) > 1 else os.path.normpath(default_map)

    gp = GlobalPlanner(map_path)
    # red spawn -> a point across the field
    wp = gp.plan((-5.0, 3.0), (4.8, -3.5))
    print(f"plan -> {len(wp)} waypoints")
    for p in wp[:5]:
        print(f"  {p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}")
