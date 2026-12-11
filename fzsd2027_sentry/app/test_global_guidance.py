"""Offline PGM guidance regressions; no ROS or simulator process is needed.

Validate complete, continuous returned polylines against independently loaded
occupied-pixel polygons.  Unknown boxes model lidar obstacles absent from PGM,
including rotated corners that shortcutting and smoothing must not cut across.
"""
from pathlib import Path
import math

import numpy as np
from PIL import Image
import pytest
import yaml
from shapely import affinity
from shapely.geometry import LineString, MultiPoint, box
from shapely.ops import unary_union

from global_planner import GlobalPlanner


HERE = Path(__file__).resolve().parent
ROBOT_RADIUS = math.hypot(0.30, 0.25)
COVERAGE = [(15, 0), (15, 11), (-15, 11), (-15, -11), (15, -11),
            (15, 0), (-15, 0), (-15, 10), (15, -10), (-15, -10),
            (15, 10), (-15, 0)]
PERIMETER = [(18, 13), (-18, 13), (-18, -13), (18, -13), (15, 0)]
LEGS = list(zip([(-15, 0)] + COVERAGE[:-1], COVERAGE))
LEGS += list(zip([(15, 0)] + PERIMETER[:-1], PERIMETER))


@pytest.fixture(scope='module')
def planner():
    config = yaml.safe_load((HERE / 'bridge_params.yaml').read_text())
    params = config['/**']['ros__parameters']
    return GlobalPlanner(str(HERE / 'map/big_arena.yaml'),
                         inflation_radius=params['inflation_radius'],
                         downsample_interval=params['map_waypoint_interval'])


@pytest.fixture(scope='module')
def pgm_geometry():
    """Build pixel-area polygons directly from PGM, without planner query code."""
    path = HERE / 'map/big_arena.yaml'
    config = yaml.safe_load(path.read_text())
    pixel = np.asarray(Image.open(path.parent / config['image']), dtype=float)
    probability = pixel / 255. if config.get('negate', 0) else 1. - pixel / 255.
    occupied = probability >= config.get('occupied_thresh', .65)
    resolution = config['resolution']
    ox, oy, _ = config['origin']
    height = occupied.shape[0]
    runs = []
    for row, mask in enumerate(occupied):
        # Merge each occupied horizontal run before the polygon union.
        transitions = np.diff(np.r_[False, mask, False].astype(int))
        starts, ends = np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)
        y = oy + (height - 1 - row) * resolution
        runs.extend(box(ox + a * resolution, y,
                        ox + b * resolution, y + resolution)
                    for a, b in zip(starts, ends))
    return unary_union(runs), resolution


def continuous_route(path, start, goal):
    assert path is not None, f'no route from {start} to {goal}'
    values = np.asarray(path, dtype=float)
    assert len(values) >= 2
    assert values.shape[1] == 3
    assert np.isfinite(values).all()
    np.testing.assert_allclose(values[0, :2], start, atol=1e-8)
    np.testing.assert_allclose(values[-1, :2], goal, atol=1e-8)
    return LineString(values[:, :2])


@pytest.mark.parametrize('start,goal', LEGS)
def test_coverage_and_perimeter_segments_keep_pgm_clearance(planner, pgm_geometry, start, goal):
    geometry, resolution = pgm_geometry
    line = continuous_route(planner.plan(start, goal), start, goal)
    # EDT represents distances to occupied cell centres, whereas this independent
    # geometry contains whole pixel areas.  Allow one cell diagonal for that
    # quantisation, then still require clearance for the complete robot footprint.
    minimum = planner.inflation_radius - math.sqrt(2.) * resolution
    assert minimum > ROBOT_RADIUS
    assert line.distance(geometry) >= minimum, f'route cuts an inflated PGM corner: {start} -> {goal}'
    assert not line.buffer(ROBOT_RADIUS).intersects(geometry)
    direct = math.dist(start, goal)
    assert line.length < direct * 1.5, 'route has an excessive detour'


@pytest.mark.parametrize('point', [(-20.01, 0), (20.01, 0), (0, -15.01), (0, 15.01),
                                  (-10, -6), (0, 4), (-20, 0), (0, 15)])
def test_outside_or_occupied_endpoints_are_rejected(planner, point):
    assert planner.plan((-15, 0), point) is None
    assert planner.plan(point, (-15, 0)) is None


def boundary_points(shape, spacing=.015):
    boundary = shape.boundary
    arc = np.linspace(0., boundary.length, int(math.ceil(boundary.length / spacing)) + 1)
    return np.asarray([(boundary.interpolate(s).x, boundary.interpolate(s).y, .25) for s in arc])


@pytest.mark.parametrize('shape', [
    box(-.6, -1.1, .6, 1.1),
    affinity.rotate(box(-.6, -1.3, .6, 1.3), 35.),
    unary_union([box(-1., -1., 1., 1.), box(.8, .7, 2.2, 1.5)]),
], ids=['central_box', 'rotated_box', 'offset_corner'])
def test_unknown_obstacle_survives_shortcut_smoothing_and_resampling(planner, pgm_geometry, shape):
    start, goal = (-4., 0.), (4., 0.)
    baseline = continuous_route(planner.plan(start, goal), start, goal)
    assert baseline.intersects(shape), 'fixture must block the original PGM route'
    before = planner.obstacle.copy()
    line = continuous_route(planner.plan(start, goal, extra_points=boundary_points(shape)), start, goal)
    geometry, resolution = pgm_geometry
    minimum = planner.inflation_radius - math.sqrt(2.) * resolution
    assert line.distance(shape) >= minimum, 'fused-obstacle corner was cut during postprocessing'
    assert line.distance(geometry) >= minimum
    assert not line.buffer(ROBOT_RADIUS).intersects(shape)
    assert line.length > baseline.length
    assert line.length < 1.8 * baseline.length
    np.testing.assert_array_equal(planner.obstacle, before)
    unmodified = continuous_route(planner.plan(start, goal), start, goal)
    assert unmodified.intersects(shape), 'temporary lidar obstacles leaked into the static PGM'


def test_lidar_obstacle_at_goal_is_rejected(planner):
    shape = box(-.2, -.2, .2, .2)
    assert planner.plan((-4., 0.), (0., 0.), extra_points=boundary_points(shape)) is None


def test_unknown_low_points_add_eight_padding_directions_at_robot_height(planner):
    source = np.array([[.01],[.01],[.30]],dtype=np.float32)
    expanded = planner.expand_unknown_points(source,padding=.25)
    np.testing.assert_array_equal(expanded[:,:1],source)
    assert expanded.shape == (3,9)
    offsets = expanded[:2,1:]-source[:2]
    np.testing.assert_allclose(np.linalg.norm(offsets,axis=0),.25,atol=1e-10)
    np.testing.assert_allclose(expanded[2,1:],.25)
    np.testing.assert_allclose(offsets[:,::2],[[.25,0.,-.25,0.],[0.,.25,0.,-.25]],atol=1e-10)


def test_unknown_expansion_preserves_all_original_3d_points_and_deduplicates_xy_voxels(planner):
    source = np.array([[.01,.02,.25],[.01,.02,.01],[.15,.50,.25]])
    expanded = planner.expand_unknown_points(source)
    np.testing.assert_array_equal(expanded[:,:3],source)
    assert expanded.shape == (3,3+16)  # first two columns share one .12m XY voxel


def test_known_pgm_surfaces_and_out_of_height_returns_are_not_padded(planner):
    source = np.array([[-10.,.01,.02,.03],[-6.,.01,.02,.03],[.25,.09,.71,2.]])
    expanded = planner.expand_unknown_points(source)
    np.testing.assert_array_equal(expanded,source)
    assert not np.shares_memory(expanded,source)


def test_unknown_height_band_includes_both_endpoints_and_respects_max_height(planner):
    source = np.array([[.01,.25,.5],[.01,.01,.01],[.10,.70,.50]])
    expanded = planner.expand_unknown_points(source,max_height=.70,z_robot=.30)
    assert expanded.shape == (3,3+24)
    np.testing.assert_allclose(expanded[2,3:],.30)
    shorter = planner.expand_unknown_points(source,max_height=.40)
    assert shorter.shape == (3,3+8)


def test_unknown_expansion_retains_out_of_bounds_and_nonfinite_returns(planner):
    source = np.array([[25.,np.nan,.01,0.],[30.,.01,.01,np.inf],[.25,.25,np.nan,.25]])
    expanded = planner.expand_unknown_points(source)
    np.testing.assert_array_equal(expanded,source)


def test_unknown_expansion_does_not_mutate_map_or_input(planner):
    source = np.array([[.01,.25],[.01,.01],[.20,.30]])
    before = source.copy()
    occupied, inflated, distance = planner.obstacle.copy(),planner.inflated.copy(),planner.distance.copy()
    expanded = planner.expand_unknown_points(source)
    expanded[0,0] = 999.
    np.testing.assert_array_equal(source,before)
    np.testing.assert_array_equal(planner.obstacle,occupied)
    np.testing.assert_array_equal(planner.inflated,inflated)
    np.testing.assert_array_equal(planner.distance,distance)


def test_unknown_expansion_handles_disabled_none_empty_and_invalid_shapes(planner):
    assert planner.expand_unknown_points(None) is None
    empty = np.empty((3,0))
    assert planner.expand_unknown_points(empty).shape == (3,0)
    source = np.array([[.01],[.01],[.25]])
    np.testing.assert_array_equal(planner.expand_unknown_points(source,padding=0.),source)
    np.testing.assert_array_equal(planner.expand_unknown_points(source,padding=-.1),source)
    with pytest.raises(ValueError,match='shape'):
        planner.expand_unknown_points(np.zeros((2,10)))
    with pytest.raises(ValueError,match='finite'):
        planner.expand_unknown_points(source,padding=np.nan)


@pytest.mark.parametrize('negate,free_pixel,occupied_pixel,unknown_pixel',[
    (0,254,0,205),
    (1,0,254,50),
    (1,0,254,205),
])
def test_saved_unknown_corridor_is_blocked_with_both_negate_conventions(
        tmp_path,negate,free_pixel,occupied_pixel,unknown_pixel):
    pixels = np.full((30,60),occupied_pixel,dtype=np.uint8)
    pixels[3:27,3:57] = free_pixel
    pixels[3:27,29:31] = unknown_pixel
    Image.fromarray(pixels).save(tmp_path/'partial.pgm')
    config = {'image':'partial.pgm','resolution':.1,'origin':[0.,0.,0.],
              'negate':negate,'free_thresh':.196,'occupied_thresh':.65,'mode':'trinary'}
    (tmp_path/'partial.yaml').write_text(yaml.safe_dump(config))
    partial = GlobalPlanner(str(tmp_path/'partial.yaml'),inflation_radius=.2)
    assert not partial.obstacle[10,10]
    assert partial.obstacle[10,29]
    assert partial.is_free((1.,1.5)) and partial.is_free((5.,1.5))
    assert partial.plan((1.,1.5),(5.,1.5)) is None


def test_raw_clear_reference_becomes_blocked_by_the_same_padded_fused_field(planner):
    raw = np.array([[0.],[0.],[.25]])
    expanded = planner.expand_unknown_points(raw,padding=.45)
    a,b = (-.8,-1.),(-.8,1.)
    raw_field = planner.fused_distance(raw[:2].T)
    padded_field = planner.fused_distance(expanded[:2].T)
    assert planner.segment_free(a,b,distance=raw_field)
    assert not planner.segment_free(a,b,distance=padded_field)
    raw_min = float(np.min(np.linalg.norm(raw[:2].T-np.array([-.8,0.]),axis=1)))
    padded_min = float(np.min(np.linalg.norm(expanded[:2].T-np.array([-.8,0.]),axis=1)))
    assert raw_min > planner.inflation_radius-planner.resolution
    assert padded_min < planner.inflation_radius-planner.resolution


def test_cached_curve_chord_is_pgm_clear_but_unsafe_in_fused_distance(planner):
    before = planner.distance.copy()
    cloud = planner.expand_unknown_points(np.array([[0.],[0.],[.25]]),padding=.45)
    field = planner.fused_distance(cloud[:2].T)
    angles = np.linspace(-math.pi/2,math.pi/2,7)
    curve = 1.4*np.column_stack([np.cos(angles),np.sin(angles)])
    assert all(planner.segment_free(a,b,distance=field) for a,b in zip(curve[:-1],curve[1:]))
    # Skipping four valid bend points used to pass a PGM-only cached join.
    assert planner.segment_free(curve[0],curve[4])
    assert not planner.segment_free(curve[0],curve[4],distance=field)
    np.testing.assert_array_equal(planner.distance,before)


@pytest.mark.parametrize('center,velocity', [
    ((0., 0.), (1.7, .4)),                 # open central lane
    ((19., 0.), (0., 1.8)),               # parallel to the east wall
    ((19., 0.), (-1., 1.5)),              # move away while retaining tangency
    ((0., 14.), (1.8, 0.)),               # parallel to the north wall
])
def test_pgm_velocity_guard_preserves_open_tangent_and_escape_motion(planner, center, velocity):
    safe = planner.constrain_velocity(center, velocity, velocity)
    np.testing.assert_allclose(safe, velocity, atol=1e-10)


def test_pgm_velocity_guard_only_reduces_approaching_wall_component(planner):
    safe = planner.constrain_velocity((19., 0.), (2., .8), (0., 0.))
    assert 0. < safe[0] < 1.
    assert safe[1] == pytest.approx(.8, abs=1e-10)
    assert np.linalg.norm(safe) <= np.linalg.norm((2., .8))


def test_pgm_velocity_guard_uses_measured_braking_need(planner):
    slow = planner.constrain_velocity((18.1, 0.), (.1, 0.), (0., 0.))
    fast_actual = planner.constrain_velocity((18.1, 0.), (.1, 0.), (2., 0.))
    assert slow[0] == pytest.approx(.1)
    assert fast_actual[0] == pytest.approx(0.)


@pytest.mark.parametrize('guard_margin',[.08,.30],ids=['margin_008','margin_030'])
@pytest.mark.parametrize('start,requested', [
    ((17.2, 0.), (2., 0.)),
    ((-17.2, 0.), (-2., 0.)),
    ((0., 12.2), (0., 2.)),
    ((17.2, 12.2), (math.sqrt(2.), math.sqrt(2.))),
    ((17.2, 12.5), (math.sqrt(2.), math.sqrt(2.))),
    ((17.5, 12.2), (math.sqrt(2.), math.sqrt(2.))),
    ((17.2, 12.2), (1., math.sqrt(3.))),
    ((17.2, 12.2), (math.sqrt(3.), 1.)),
], ids=['east_wall', 'west_wall', 'north_wall', 'northeast_corner',
        'corner_offset_north', 'corner_offset_east', 'corner_angle_60', 'corner_angle_30'])
def test_pgm_guard_braking_rollout_with_latency_keeps_whole_footprint_clear(
        planner,pgm_geometry,start,requested,guard_margin,request):
    geometry, _ = pgm_geometry
    position = np.asarray(start, dtype=float)
    velocity = np.asarray(requested, dtype=float)
    desired = velocity.copy()
    dt, braking, delay = .01, 1.5, .15
    delayed = [desired.copy() for _ in range(round(delay / dt))]
    trace = [position.copy()]
    for _ in range(500):
        safe = planner.constrain_velocity(position, desired, velocity,
                                          reaction_time=delay, braking_acceleration=braking,
                                          footprint_radius=ROBOT_RADIUS+guard_margin)
        delayed.append(safe)
        target = delayed.pop(0)
        change = target - velocity
        length = np.linalg.norm(change)
        velocity += change * min(1., braking * dt / max(length, 1e-12))
        position += velocity * dt
        trace.append(position.copy())
    # The actuator model is independent of the guard, includes its entire stated
    # reaction delay, and limits the complete acceleration vector (not each axis).
    swept_center = LineString(trace)
    if guard_margin == .08:
        assert swept_center.distance(geometry) > ROBOT_RADIUS + .02
    assert not swept_center.buffer(ROBOT_RADIUS).intersects(geometry)
    # Minkowski-sum each continuous translation segment with the actual .6x.5m
    # rectangle, rather than substituting a circle or testing isolated poses.
    # In these omni rollouts chassis yaw stays zero.  Polygon distances include
    # entire occupied PGM pixel areas, without subtracting a raster allowance
    # from the required new .25m comfort threshold.
    corners = np.array([[-.30,-.25],[-.30,.25],[.30,-.25],[.30,.25]])
    clearance = min(MultiPoint(np.vstack([a+corners,b+corners])).convex_hull.distance(geometry)
                    for a,b in zip(trace[:-1],trace[1:]))
    request.node.user_properties.extend([('guard_margin',guard_margin),
                                         ('continuous_footprint_clearance',clearance)])
    assert clearance > (.25 if guard_margin == .30 else .02)


def test_soft_comfort_retains_extra_clearance_without_changing_hard_footprint():
    mask=np.zeros((140,140),dtype=bool);mask[60:80,60:80]=True
    planner=GlobalPlanner.from_obstacle_mask(mask,.05,[-3.5,-3.5],inflation_radius=.30)
    planner.preferred_clearance=.65
    path=planner.plan((-2.,0.),(2.,0.))
    assert path and planner.inflation_radius==.30
    assert all(planner.segment_free(a,b,margin=.25) for a,b in zip(path,path[1:]))


def test_preferred_route_still_allows_narrow_hard_feasible_corridor():
    mask=np.zeros((100,140),dtype=bool);mask[:40]=True;mask[60:]=True
    planner=GlobalPlanner.from_obstacle_mask(mask,.05,[-3.5,-2.5],inflation_radius=.30)
    planner.preferred_clearance=.65
    path=planner.plan((-2.,0.),(2.,0.))
    assert path and planner.inflation_radius==.30
    assert all(planner.segment_free(a,b) for a,b in zip(path,path[1:]))


def test_narrow_passage_is_not_rejected_for_a_longer_wide_detour():
    mask=np.zeros((160,200),dtype=bool)
    # Two finite 3.2m walls leave an .80m passage; a wide detour also exists.
    mask[48:112,90:92]=True
    mask[48:112,108:110]=True
    planner=GlobalPlanner.from_obstacle_mask(mask,.05,[-5.,-4.],inflation_radius=.30)
    planner.preferred_clearance=.55
    path=planner.plan((0.,-2.8),(0.,2.8))
    assert path
    middle=[p for p in path if abs(p[1])<1.6]
    assert middle and max(abs(p[0]) for p in middle)<.35
    assert sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))<6.
    assert all(planner.segment_free(a,b) for a,b in zip(path,path[1:]))


def test_passage_narrower_than_the_physical_envelope_stays_blocked():
    mask=np.ones((160,100),dtype=bool);mask[:,45:56]=False
    planner=GlobalPlanner.from_obstacle_mask(mask,.05,[-2.5,-4.],inflation_radius=.30)
    planner.preferred_clearance=.55
    assert planner.plan((0.,-2.8),(0.,2.8)) is None
