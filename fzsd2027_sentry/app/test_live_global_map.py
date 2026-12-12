from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
from nav_msgs.msg import OccupancyGrid

from global_planner import GlobalPlanner
from local_grid import LocalGrid
from neupan_ros2_bridge import NeuPANBridge


def wall_map():
    cells = np.zeros((60, 80), dtype=np.int8)
    cells[:38, 40] = 100
    cells[40:45, 10:15] = -1
    return cells


def message(cells):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = .1
    msg.info.height, msg.info.width = cells.shape
    msg.info.origin.orientation.w = 1.
    msg.data = cells.ravel().tolist()
    return msg


def bridge():
    n = object.__new__(NeuPANBridge)
    n.map_frame = 'map'
    n._pending_global_map = None
    n._live_global_map_at = -float('inf')
    n._live_global_cells = n._live_global_geometry = None
    n.global_planner = None
    params = dict(inflation_radius=.3,route_preferred_clearance=.4,
                  map_waypoint_interval=.2,global_unknown_is_obstacle=False)
    n.get_parameter = lambda name:NS(value=params[name])
    n.get_logger = Mock(return_value=Mock())
    n._publish_global_map = Mock()
    n.goal = None
    return n


def test_live_map_route_keeps_wall_after_local_observations_expire():
    cells = wall_map()
    p = GlobalPlanner.from_occupancy_grid(cells,.1,(0.,0.),inflation_radius=.3,
                                        unknown_is_obstacle=False)
    grid = LocalGrid(.1,(8.,6.),(4.,3.),decay=6.)
    grid.update(np.array([[4.05],[2.05],[.3]]),100.)
    grid.update(np.empty((3,0)),107.)
    assert not grid.occupied().any()
    assert not p.is_free((4.05,2.05))
    assert not p.segment_free((2.,2.),(6.,2.))
    assert p.is_free((1.25,4.25))  # unknown, not an obstacle in navigation
    route = p.plan((2.,2.),(6.,2.))
    assert route and max(point[1] for point in route)>4.1
    assert all(p.segment_free(a[:2],b[:2]) for a,b in zip(route,route[1:]))
    # The displayed/source map keeps its unknown cells and south/north convention.
    assert np.all(p.pixel[::-1][40:45,10:15] == 205)
    np.testing.assert_array_equal(cells,wall_map())


def test_map_callback_rejects_wrong_frame_and_rotated_origin():
    n = bridge()
    msg = message(wall_map())
    msg.header.frame_id = 'odom'
    n.live_map_callback(msg);n.process_live_global_map()
    assert n.global_planner is None
    msg.header.frame_id = 'map';msg.info.origin.orientation.z = .1
    n.live_map_callback(msg);n.process_live_global_map()
    assert n.global_planner is None


def test_live_map_update_stops_and_replans_when_new_wall_crosses_cached_route():
    n = bridge()
    n.live_map_callback(message(np.zeros((60,80),dtype=np.int8)))
    n.process_live_global_map()
    n.goal = np.array([[6.],[2.],[0.]])
    n.robot_state = np.array([[2.],[2.],[0.]])
    n._manual_path=n.failed=n.arrived=False
    n._map_route=[[2.,2.,0.],[6.,2.,0.]];n._avoid_route=None
    n._unfreeze_route=Mock();n._publish_stop=Mock()
    n._update_reference_path=Mock(return_value=False)
    n._live_global_map_at=-float('inf')
    n.live_map_callback(message(wall_map()));n.process_live_global_map()
    n._publish_stop.assert_called_once()
    n._update_reference_path.assert_called_once_with(reason='live map updated',force=True)
    assert n._map_route is None and n.failed


def test_local_inflation_includes_whole_cell_and_plan_does_not_erase_cached_band():
    grid = LocalGrid(.1,(4.,4.),(0.,0.))
    grid.update(np.array([[.05],[.05],[.3]]),100.)
    assert not grid.is_free((.35,.05),.3)
    before = grid.inflated_occupancy(.3).copy()
    grid.plan((.35,.05),(1.05,.05),.3)
    np.testing.assert_array_equal(grid.inflated_occupancy(.3),before)


def test_local_route_keeps_continuous_clearance_around_wall_corner():
    grid = LocalGrid(.1,(8.,8.),(0.,0.))
    ys = np.arange(-1.95,2.,.1)
    grid.update(np.vstack([np.full(len(ys),.05),ys,np.full(len(ys),.3)]),100.)
    route = grid.plan((-1.,-1.),(1.,-1.),.3)
    assert route
    samples = np.vstack([np.linspace(a[:2],b[:2],150) for a,b in zip(route,route[1:])])
    # Distance to the actual occupied rectangle [0,.1] x [-2,2].
    offset = np.maximum(np.maximum([0.,-2.]-samples,samples-[.1,2.]),0.)
    assert np.linalg.norm(offset,axis=1).min() >= .3


def test_live_map_mode_never_falls_back_to_local_only_before_first_map():
    n=bridge();n.use_live_global_map=True
    waypoints, reason=n._build_waypoints(np.array([[1.],[1.],[0.]]))
    assert waypoints is None and reason=='waiting for current live map'


@pytest.mark.parametrize('cells', [np.array([[101]]),np.array([[-2]]),np.empty((0,0))])
def test_invalid_map_values_do_not_create_routes(cells):
    with pytest.raises(ValueError):GlobalPlanner.from_occupancy_grid(cells,.1,(0.,0.))
