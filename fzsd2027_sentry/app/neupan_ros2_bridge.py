#!/usr/bin/env python3
"""ROS 2 bridge between the NeuPAN 3D planner and the fzsd2026 sentry robot.

The sentry is modelled as a 3D box (see ``planner.yaml``: ``length/width/height/z_robot``),
so the planner expects obstacle points in a *ground-referenced* frame:

    z = 0      -> the floor the robot drives on
    z = z_robot -> centre of the robot box

This node

* reads the robot pose from the chassis odometry,
* converts the 3D lidar points into that ground-referenced map frame,
* runs NeuPAN at a fixed rate and forwards the velocity command to the chassis,
* broadcasts ``map -> odom`` and ``odom -> base_footprint`` so RViz can show the scene,
* builds global reference paths on the current mapping grid or a loaded static map,
* publishes the planner internals (paths, DUNE/NRMP points, filtered cloud, goal).

Subscribed
    ~/odom_topic          nav_msgs/Odometry        robot pose (default <ns>/chassis_odometry_gt)
    ~/points_topic        sensor_msgs/PointCloud2 3D lidar (default <ns>/livox/lidar)
    ~/goal_topic          geometry_msgs/PoseStamped RViz "2D Goal Pose" (default /goal_pose)
    ~/initial_path_topic  nav_msgs/Path            external reference path (default /initial_path)

Published
    <ns>/robot_base/chassis_cmd   rmoss_interfaces/ChassisCmd  chassis velocity command
    /neupan_plan                  nav_msgs/Path   optimised trajectory (receding horizon)
    /neupan_ref_state             nav_msgs/Path   reference states
    /neupan_initial_path          nav_msgs/Path   initial/reference global path
    /neupan_global_path           nav_msgs/Path   A* path (only when the global planner is on)
    /neupan_global_map            nav_msgs/OccupancyGrid planning map (transient-local)
    /neupan_obstacles             sensor_msgs/PointCloud2  filtered obstacle points (map frame)
    /neupan_goal                  geometry_msgs/PoseStamped current goal
    /dune_point_markers           visualization_msgs/MarkerArray
    /nrmp_point_markers           visualization_msgs/MarkerArray
    /robot_marker                 visualization_msgs/Marker  robot box
    /neupan_status                std_msgs/String  JSON summary for the web UI (5 Hz)
    /tf, /tf_static               TF tree map -> odom -> base_footprint

Subscribed (control)
    /neupan_cancel                std_msgs/Empty   stop and clear the goal (web "stop")
    /neupan_set_params            std_msgs/String  live-tune q_s/p_u/eta/d_max/d_min/ref_speed
                                                   (JSON, {"reset": true} restores the yaml)
    /neupan_set_map               std_msgs/String  load a map_server yaml as the global
                                                   map (empty string = disable)

Run it with::

    ros2 run  # (standalone script)
    python3 example/fzsd2026/neupan_ros2_bridge.py --ros-args \
        --params-file example/fzsd2026/bridge_params.yaml
"""

import json
import math
import os
import sys
import time
from array import array
from contextlib import nullcontext
from threading import Lock

import yaml
from collections import deque

import numpy as np
import torch
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped, Twist
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty, Header, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

try:  # Humble and newer expose point_cloud2 through sensor_msgs_py
    from sensor_msgs_py import point_cloud2 as pc2
except ImportError:  # pragma: no cover - ROS 1 style layout / older builds
    from sensor_msgs import point_cloud2 as pc2

from rmoss_interfaces.msg import ChassisCmd, Gimbal

CUR_DIR = os.path.dirname(os.path.abspath(__file__))
NEUPAN_DIR = os.path.normpath(os.path.join(CUR_DIR, '..'))
sys.path.insert(0, NEUPAN_DIR)
sys.path.insert(0, CUR_DIR)

from neupan import neupan  # noqa: E402
from mapping_evidence import endpoint_evidence, self_hit_mask
from real_cloud import ground_relative, TerrainGroundFilter
from lidar_geometry import mounting_transform, process_scan
from scan_pose import pose_at_time
from scan_pose3d import pose3d_at_time, rotation_matrix, unit_quaternion

try:
    from global_planner import GlobalPlanner
except ImportError:  # pragma: no cover - PIL/scipy missing
    GlobalPlanner = None

try:
    from local_grid import LocalGrid
except ImportError:  # pragma: no cover
    LocalGrid = None


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def quat_to_yaw(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.z * q.z + q.y * q.y))


def decode_xyz(msg: PointCloud2):
    """Fast PointCloud2 -> (N, 3) float32 array of the x/y/z fields (or None)."""
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0 or not msg.data:
        return None
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        return None
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if raw.size < n * msg.point_step:
        n = raw.size // msg.point_step
        if n <= 0:
            return None
        raw = raw[:n * msg.point_step]
    rows = raw.reshape(n, msg.point_step)
    xyz = np.empty((n, 3), dtype=np.float32)
    for i, name in enumerate(('x', 'y', 'z')):
        off = fields[name].offset
        xyz[:, i] = np.frombuffer(rows[:, off:off + 4].tobytes(), dtype=np.float32)
    finite = np.isfinite(xyz).all(axis=1)
    return xyz[finite]


def _path_length(path) -> float:
    """Planar length of a list of [x, y, ...] waypoints."""
    total = 0.0
    for a, b in zip(path[:-1], path[1:]):
        total += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
    return total


def scalar(value) -> float:
    """float() for tensors (without the requires_grad warning) and plain numbers."""
    if hasattr(value, 'item'):
        try:
            return float(value.item())
        except (ValueError, RuntimeError):
            pass
    return float(value)


def resolve_path(path: str, base_dir: str) -> str:
    """Resolve ``path`` against the cwd, then against ``base_dir``."""
    if os.path.isabs(path) or not path:
        return path
    if os.path.exists(path):
        return os.path.abspath(path)
    candidate = os.path.join(base_dir, path)
    if os.path.exists(candidate):
        return candidate
    return os.path.abspath(path)


from command_direction import limit_nearby_side_velocity, preserve_direction
from corridor import limits as corridor_limits,bilateral_obstacles
from approach import speed_limit as approach_speed_limit
from tracking_diagnostics import snapshot as tracking_snapshot


class NeuPANBridge(Node):
    def __init__(self):
        super().__init__('neupan_bridge')

        # ----------------------------- parameters ----------------------------- #
        self.declare_parameter('robot_ns', 'red_standard_robot1')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('navigation_reference', 'chassis')
        self.declare_parameter('sensor_self_yaw_swept', False)
        self.declare_parameter('sensor_self_rotation_covered',False)
        self.declare_parameter('planner_config', '')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('publish_visualization', True)
        self.declare_parameter('viz_rate', 15.0)      # plan/ref/markers publish rate [Hz]
        self.declare_parameter('pointcloud_processing_rate',0.0)  # 0 keeps immediate legacy processing
        self.declare_parameter('cloud_rate', 12.0)    # filtered cloud publish rate [Hz]
        self.declare_parameter('status_rate', 20.0)   # /neupan_status rate [Hz]
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('relay_robot_tf', True)
        self.declare_parameter('robot_marker_follow_tf', False)
        self.declare_parameter('independent_odometry_reception', False)
        self.declare_parameter('guard_preserve_direction', False)

        # sensor / point-cloud preprocessing
        self.declare_parameter('odom_topic', '')
        self.declare_parameter('points_topic', '')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('initial_path_topic', '/initial_path')
        self.declare_parameter('lidar_height', 0.0)      # 0 -> auto-detect from the cloud
        self.declare_parameter('chassis_clearance', .076)  # chassis above URDF base_footprint
        self.declare_parameter('ground_clearance', 0.10)  # reject GPU floor-return band
        self.declare_parameter('mapping_floor_tolerance', -1.)
        self.declare_parameter('max_points', 600)
        self.declare_parameter('self_filter_margin', 0.10)
        self.declare_parameter('footprint_radius', 0.0)  # 0 derives a radius from the box
        self.declare_parameter('points_body_filtered', False)
        self.declare_parameter('fit_local_ground', False)
        self.declare_parameter('ground_filter_mode', 'plane')
        self.declare_parameter('ground_fit_max_slope', .08)
        self.declare_parameter('expected_points_frame', '')
        self.declare_parameter('raw_mounted_points', False)
        self.declare_parameter('sensor_mount_xyz', [0.,0.,0.])
        self.declare_parameter('sensor_mount_rpy', [0.,0.,0.])
        self.declare_parameter('sensor_self_boxes', [-.30,-.25,-.03,.30,.25,.60])
        self.declare_parameter('sensor_self_margin', .02)
        self.declare_parameter('max_range', 12.0)

        # local occupancy grid used to plan the reference path (A* on live lidar)
        self.declare_parameter('use_local_grid', True)   # rolling grid (clearance/detours)
        self.declare_parameter('use_local_planner', True)  # A* reference path on that grid
        self.declare_parameter('local_grid_size', [40.0, 40.0])
        self.declare_parameter('local_grid_resolution', 0.1)
        self.declare_parameter('local_grid_decay', 6.0)
        self.declare_parameter('local_inflation', 0.45)
        self.declare_parameter('local_lookahead', 4.0)
        # guidance mode: the global layer only *advises a direction*; the reference path
        # stays a short segment so the real-time planner keeps its freedom
        self.declare_parameter('guidance_mode', False)
        self.declare_parameter('guide_lookahead', 3.0)
        self.declare_parameter('guide_update_interval', 0.5)
        self.declare_parameter('guide_min_turn', 0.35)   # hysteresis [rad]
        self.declare_parameter('guide_window', 7.0)      # route mode: only guide this far
        # EXPERIMENTAL (default off): keep the first accepted A* route for the whole
        # goal instead of re-choosing a route every replan; only the near-end window is
        # refreshed from live observations.  It stabilises the single-goal scenario
        # (7.8-9.9 s) but can make dynamic avoidance slower, so evaluate it per scene.
        self.declare_parameter('freeze_route', False)
        self.declare_parameter('freeze_window', 4.0)     # metres of fresh near-end path
        self.declare_parameter('freeze_min_clouds', 3)   # wait for a few lidar frames
        # VFH-style reactive guidance (greedy / non-optimal but robust, the "gap" method)
        self.declare_parameter('vfh_range', 4.0)
        self.declare_parameter('vfh_clearance', 0.9)
        self.declare_parameter('vfh_sectors', 72)
        self.declare_parameter('vfh_w_goal', 1.0)
        self.declare_parameter('vfh_w_clear', 1.6)
        self.declare_parameter('vfh_w_smooth', 0.5)

        self.declare_parameter('replan_interval', 0.8)
        self.declare_parameter('max_path_deviation', 2.0)   # re-anchor further off the path
        self.declare_parameter('max_recoveries', 8)
        self.declare_parameter('reverse_speed', 0.40)        # back-out speed [m/s]
        self.declare_parameter('speed_adapt', True)          # slow down near obstacles
        self.declare_parameter('align_yaw', False)            # turn the chassis towards travel
        self.declare_parameter('align_yaw_gain', 1.5)
        self.declare_parameter('chassis_mode', 'velocity')
        self.declare_parameter('gimbal_state_timeout', 0.4)
        self.declare_parameter("min_ref_speed", 0.6)
        self.declare_parameter("slowdown_distance", 0.8)

        # stuck detection / recovery
        self.declare_parameter('use_startup_waypoints', True)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('max_detours', 4)
        self.declare_parameter('detour_step', 0.9)
        self.declare_parameter('stuck_time', 1.0)
        self.declare_parameter('stuck_distance', 0.05)

        # global planner (A*) on a static map
        self.declare_parameter('use_global_planner', False)
        self.declare_parameter('global_map', '')
        self.declare_parameter('global_unknown_is_obstacle', True)
        self.declare_parameter('use_live_global_map', False)
        self.declare_parameter('independent_pointcloud_reception', False)
        self.declare_parameter('inflation_radius', 0.45)
        self.declare_parameter('route_preferred_clearance',0.0)
        self.declare_parameter('adaptive_route_clearance',False)
        self.declare_parameter('simulation_travel_heading',False)
        self.declare_parameter('map_waypoint_interval', 0.35)

        # command smoothing (silky motion): first-order filter + acceleration limit
        self.declare_parameter('cmd_filter_tau', 0.10)       # s, 0 = no filtering
        self.declare_parameter('max_linear_accel', 2.0)      # m/s^2, 0 = no limit
        self.declare_parameter('max_angular_accel', 8.0)     # rad/s^2, 0 = no limit
        self.declare_parameter('lateral_deadband', 0.0)
        self.declare_parameter('side_obstacle_max_lateral_speed', 0.0)
        self.declare_parameter('torch_threads', 1)
        self.declare_parameter('map_guard_enabled', True)
        self.declare_parameter('map_guard_margin', 0.30)
        self.declare_parameter('local_guard_enabled', True)
        self.declare_parameter('local_guard_margin', 0.30)
        self.declare_parameter('local_guard_update_interval', 0.20)
        self.declare_parameter('unknown_obstacle_padding', 0.45)
        self.declare_parameter('publish_mapping_observations', False)

        # start-up behaviour
        self.declare_parameter('startup_goal', [-99.0, -99.0, 0.0])  # sentinel -> use yaml waypoints
        self.declare_parameter('max_linear_speed', 0.0)   # 0 -> planner value
        self.declare_parameter('max_angular_speed', 0.0)

        self.robot_ns = str(self.get_parameter('robot_ns').value).strip('/')
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.vis = bool(self.get_parameter('publish_visualization').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.robot_marker_follow_tf = bool(self.get_parameter('robot_marker_follow_tf').value)
        self.guard_preserve_direction = bool(self.get_parameter('guard_preserve_direction').value)

        planner_config = str(self.get_parameter('planner_config').value) or os.path.join(
            CUR_DIR, 'planner.yaml')
        planner_config = resolve_path(planner_config, CUR_DIR)

        odom_topic = str(self.get_parameter('odom_topic').value) or \
            f'/{self.robot_ns}/chassis_odometry_gt'
        points_topic = str(self.get_parameter('points_topic').value) or \
            f'/{self.robot_ns}/livox/lidar'
        goal_topic = str(self.get_parameter('goal_topic').value)
        initial_path_topic = str(self.get_parameter('initial_path_topic').value)

        self.lidar_height = float(self.get_parameter('lidar_height').value)
        self.ground_clearance = float(self.get_parameter('ground_clearance').value)
        ground_mode = str(self.get_parameter('ground_filter_mode').value)
        if ground_mode not in ('plane', 'terrain'):
            raise ValueError('ground_filter_mode must be plane or terrain')
        self.terrain_ground = (TerrainGroundFilter(
            max_slope=float(self.get_parameter('ground_fit_max_slope').value))
            if ground_mode == 'terrain' else None)
        self.max_points = int(self.get_parameter('max_points').value)
        self.self_margin = float(self.get_parameter('self_filter_margin').value)
        self.max_range = float(self.get_parameter('max_range').value)

        # ----------------------------- planner -------------------------------- #
        torch.set_num_threads(max(1, int(self.get_parameter('torch_threads').value)))
        self.get_logger().info(f'loading NeuPAN config: {planner_config}')
        self.planner = neupan.init_from_yaml(planner_config)
        self.adjust_names = ('q_s', 'p_u', 'eta', 'd_max', 'd_min')
        # other parameters that are safe to change at runtime
        self.live_param_kinds = (
            ('max_linear', float), ('max_angular', float),
            ('collision_threshold', float), ('goal_tolerance', float),
            ('local_inflation', float), ('slowdown_distance', float),
            ('min_ref_speed', float), ('replan_interval', float),
            ('max_path_deviation', float), ('speed_adapt', bool),
            ('align_yaw', bool), ('align_yaw_gain', float),
            ('guidance_mode', bool), ('guide_lookahead', float), ('guide_window', float),
            ('freeze_route', bool), ('freeze_window', float),
            ('vfh_range', float), ('vfh_clearance', float), ('vfh_w_goal', float),
            ('vfh_w_clear', float), ('vfh_w_smooth', float),
        )
        self.adjust_defaults = {}
        self.adjust_current = {}
        self.ref_speed_default = float(self.planner.ref_speed)
        try:
            with open(planner_config, 'r') as f:
                raw_cfg = yaml.safe_load(f) or {}
            adjust_cfg = raw_cfg.get('adjust') or {}
            for name in self.adjust_names:
                if name in adjust_cfg:
                    self.adjust_defaults[name] = float(adjust_cfg[name])
                    self.adjust_current[name] = float(adjust_cfg[name])
        except (OSError, ValueError, TypeError) as exc:  # pragma: no cover
            self.get_logger().warn(f'cannot read the adjust defaults: {exc}')

        self.omni = self.planner.robot.kinematics == 'omni'
        self.box_length = float(getattr(self.planner.robot, 'length', 0.6) or 0.6)
        self.box_width = float(getattr(self.planner.robot, 'width', 0.5) or 0.5)
        self.box_height = float(getattr(self.planner.robot, 'height', 0.5) or 0.5)
        self.z_robot = float(getattr(self.planner.robot, 'z_robot', self.box_height / 2.0))
        radius = float(self.get_parameter('footprint_radius').value)
        if not math.isfinite(radius) or radius < 0.:
            raise ValueError('footprint_radius must be finite and nonnegative')
        self.footprint_radius = radius or math.hypot(self.box_length, self.box_width)/2.

        max_linear = float(self.get_parameter('max_linear_speed').value)
        max_angular = float(self.get_parameter('max_angular_speed').value)
        speed_bound = np.asarray(self.planner.robot.max_speed).reshape(-1)
        self.max_linear = max_linear if max_linear > 0 else float(speed_bound[0])
        self.max_angular = max_angular if max_angular > 0 else float(speed_bound[-1])
        self.cmd_filter_tau = float(self.get_parameter('cmd_filter_tau').value)
        self.max_linear_accel = float(self.get_parameter('max_linear_accel').value)
        self.max_angular_accel = float(self.get_parameter('max_angular_accel').value)
        self.lateral_deadband = float(self.get_parameter('lateral_deadband').value)
        self.side_obstacle_max_lateral_speed = float(
            self.get_parameter('side_obstacle_max_lateral_speed').value)
        if not math.isfinite(self.side_obstacle_max_lateral_speed) or self.side_obstacle_max_lateral_speed < 0.:
            raise ValueError('side_obstacle_max_lateral_speed must be finite and nonnegative')

        self.global_planner = None
        self.use_live_global_map = bool(self.get_parameter('use_live_global_map').value)
        self._pending_global_map = None
        self._live_global_cells = None
        self._live_global_geometry = None
        self._live_global_map_at = -float('inf')
        if bool(self.get_parameter('use_global_planner').value):
            map_path = resolve_path(str(self.get_parameter('global_map').value), CUR_DIR)
            if GlobalPlanner is None:
                self.get_logger().warn('use_global_planner=true but PIL/scipy are missing; '
                                       'falling back to straight reference paths')
            elif not map_path or not os.path.exists(map_path):
                self.get_logger().warn(f'global map not found: {map_path!r}; '
                                       'falling back to straight reference paths')
            else:
                self.global_planner = GlobalPlanner(
                    map_path,
                    unknown_is_obstacle=bool(self.get_parameter('global_unknown_is_obstacle').value),
                    inflation_radius=float(self.get_parameter('inflation_radius').value),
                    preferred_clearance=float(self.get_parameter('route_preferred_clearance').value),
                    downsample_interval=float(
                        self.get_parameter('map_waypoint_interval').value))
                self.get_logger().info(
                    f'global planner ready: {map_path} '
                    f'({self.global_planner.width}x{self.global_planner.height} cells, '
                    f'{self.global_planner.resolution} m)')

        self.local_grid = None
        self.use_local_planner = bool(self.get_parameter('use_local_planner').value)
        self.use_local_grid = bool(self.get_parameter('use_local_grid').value) or \
            self.use_local_planner
        self.local_inflation = float(self.get_parameter('local_inflation').value)
        self.route_preferred_clearance=float(self.get_parameter('route_preferred_clearance').value)
        self.adaptive_route_clearance=bool(self.get_parameter('adaptive_route_clearance').value)
        self.simulation_travel_heading=bool(self.get_parameter('simulation_travel_heading').value)
        if self.simulation_travel_heading and not bool(self.get_parameter('use_sim_time').value):
            raise ValueError('travel-heading progress policy is simulation-only')
        self._corridor_adjust=None
        self._corridor_speed_cap=float('inf')
        self.local_lookahead = float(self.get_parameter('local_lookahead').value)
        self.guidance_mode = bool(self.get_parameter('guidance_mode').value)
        self.guide_lookahead = float(self.get_parameter('guide_lookahead').value)
        self.guide_update_interval = float(self.get_parameter('guide_update_interval').value)
        self.guide_min_turn = float(self.get_parameter('guide_min_turn').value)
        self.guide_window = float(self.get_parameter('guide_window').value)
        self.freeze_route = bool(self.get_parameter('freeze_route').value)
        self.freeze_window = float(self.get_parameter('freeze_window').value)
        self.freeze_min_clouds = int(self.get_parameter('freeze_min_clouds').value)
        self.vfh_range = float(self.get_parameter('vfh_range').value)
        self.vfh_clearance = float(self.get_parameter('vfh_clearance').value)
        self.vfh_sectors = int(self.get_parameter('vfh_sectors').value)
        self.vfh_w_goal = float(self.get_parameter('vfh_w_goal').value)
        self.vfh_w_clear = float(self.get_parameter('vfh_w_clear').value)
        self.vfh_w_smooth = float(self.get_parameter('vfh_w_smooth').value)
        self._guide = None          # (x, y, bearing) of the current guidance point
        self._guide_at = 0.0
        self.replan_interval = float(self.get_parameter('replan_interval').value)
        self.use_startup_waypoints = bool(self.get_parameter('use_startup_waypoints').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.max_path_deviation = float(self.get_parameter('max_path_deviation').value)
        self.max_recoveries = int(self.get_parameter('max_recoveries').value)
        self.reverse_speed = float(self.get_parameter('reverse_speed').value)
        self.speed_adapt = bool(self.get_parameter('speed_adapt').value)
        self.align_yaw = bool(self.get_parameter('align_yaw').value)
        self.align_yaw_gain = float(self.get_parameter('align_yaw_gain').value)
        self.chassis_mode = str(self.get_parameter('chassis_mode').value).strip().lower()
        if self.chassis_mode not in ('velocity', 'follow_gimbal'):
            raise ValueError('chassis_mode must be velocity or follow_gimbal')
        if self.chassis_mode == 'follow_gimbal' and not self.omni:
            raise ValueError('follow_gimbal requires an omni robot')
        self.gimbal_state_timeout = float(self.get_parameter('gimbal_state_timeout').value)
        if not math.isfinite(self.gimbal_state_timeout) or self.gimbal_state_timeout <= 0.:
            raise ValueError('gimbal_state_timeout must be finite and positive')
        if self.chassis_mode == 'follow_gimbal' and self.align_yaw:
            self.get_logger().warn('follow_gimbal owns heading; disabling travel-direction align_yaw')
            self.align_yaw = False
        self.min_ref_speed = float(self.get_parameter('min_ref_speed').value)
        self.slowdown_distance = float(self.get_parameter('slowdown_distance').value)
        self.live_defaults = {
            'max_linear': self.max_linear,
            'max_angular': self.max_angular,
            'collision_threshold': float(self.planner.collision_threshold),
            'goal_tolerance': self.goal_tolerance,
            'local_inflation': self.local_inflation,
            'slowdown_distance': self.slowdown_distance,
            'min_ref_speed': self.min_ref_speed,
            'replan_interval': self.replan_interval,
            'max_path_deviation': self.max_path_deviation,
            'speed_adapt': self.speed_adapt,
            'align_yaw': self.align_yaw,
            'align_yaw_gain': self.align_yaw_gain,
            'guidance_mode': self.guidance_mode,
            'guide_lookahead': self.guide_lookahead,
            'guide_window': self.guide_window,
            'freeze_route': self.freeze_route,
            'freeze_window': self.freeze_window,
            'vfh_range': self.vfh_range,
            'vfh_clearance': self.vfh_clearance,
            'vfh_w_goal': self.vfh_w_goal,
            'vfh_w_clear': self.vfh_w_clear,
            'vfh_w_smooth': self.vfh_w_smooth,
        }
        self.stuck_time = float(self.get_parameter('stuck_time').value)
        self.stuck_distance = float(self.get_parameter('stuck_distance').value)
        if self.use_local_grid and LocalGrid is None:
            self.get_logger().warn('local occupancy grid unavailable (scipy missing?); '
                                   'reference paths will be straight lines')
            self.use_local_planner = False
            self.use_local_grid = False

        # ------------------------------ state --------------------------------- #
        self.robot_state = None      # np (3, 1): x, y, yaw in the map frame
        self.robot_odom = None       # np (3, 1): x, y, yaw in the odom frame
        self.obstacle_points = None  # np (3, N): ground-referenced map frame
        self._side_obstacle_sample = None
        self.goal = None             # np (3, 1) in the map frame
        self.arrived = False
        self._manual_path = False    # true after /initial_path: keep the drawn route
        self._last_action = (0.0, 0.0)
        self.robot_speed = 0.0       # measured chassis speed [m/s]
        self.robot_velocity_world = np.zeros(2)
        self._map_guard_count = 0
        self._local_guard_count = 0
        self._local_velocity_guard = None
        self._local_velocity_guard_grid = None
        self._local_velocity_guard_at = None
        self._filtered_cmd = np.zeros(3)  # smoothed body-frame command (vx, vy, wz)
        self._filtered_cmd_yaw = None
        self._gimbal_yaw = None
        self._gimbal_received_at = None
        self._follow_suspended = False
        self._last_chassis_type = ChassisCmd.VELOCITY
        self._last_cmd_time = 0.0
        self._lidar_height_est = None
        self._pose_history = deque()
        self._scan_pose_history = deque(maxlen=1000)
        self._scan_pose3d_history = deque(maxlen=1000)
        self._cmd_history = deque()
        self._recoveries = 0
        self._escape = None
        self._guide = None
        self.base_ref_speed = float(getattr(self.planner, 'ref_speed', 1.5))
        self._current_ref_speed = self.base_ref_speed
        self._last_replan = 0.0
        self._last_stuck_check = 0.0
        self._stuck_since = None
        self._stalled_since = None   # near-zero command while far from the goal
        self._got_goal = False
        self._last_event = ''
        self._detour_attempts = 0
        self._stop_since = None
        self.failed = False
        self._clearance_cache = None
        self._frozen_route = None    # full A* route (world/map frame), kept per goal
        self._frozen_goal = None     # goal the frozen route was built for
        self._frozen_blocked_since = None  # first time the frozen window stayed blocked
        self._last_full_route = None # full route produced by the last _build_waypoints
        self._pending_route = None   # previous A* route, waiting for a confirmation
        self._pending_goal = None
        self._stable_plans = 0       # consecutive similar A* plans
        self._cloud_count = 0        # lidar frames seen (route freeze warm-up)
        self._cloud_stamp = None
        self._map_route = None
        self._avoid_route = None
        self._avoid_distance = None
        self._dynamic_check_at = 0.0
        self._dynamic_blocked_since = None
        self._raw_action = [0.0, 0.0]
        self._solve_ms = 0.0
        self.max_detours = int(self.get_parameter('max_detours').value)
        self.detour_step = float(self.get_parameter('detour_step').value)

        self._last_log = self.get_clock().now()
        self._viz_at = 0.0
        self._cloud_at = 0.0
        self.viz_rate = max(1.0, float(self.get_parameter('viz_rate').value))
        self.cloud_rate = max(1.0, float(self.get_parameter('cloud_rate').value))
        self.status_rate = max(1.0, float(self.get_parameter('status_rate').value))

        # --------------------------- interfaces ------------------------------- #
        cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.pointcloud_processing_rate=float(self.get_parameter('pointcloud_processing_rate').value)
        if not math.isfinite(self.pointcloud_processing_rate) or self.pointcloud_processing_rate<0.:
            raise ValueError('pointcloud_processing_rate must be finite and nonnegative')
        self._pending_pointcloud=deque(maxlen=12)
        self._pointcloud_queue_lock=Lock()
        cloud_group=None
        if self.pointcloud_processing_rate>0. and bool(self.get_parameter('independent_pointcloud_reception').value):
            self._pointcloud_receive_group=MutuallyExclusiveCallbackGroup()
            cloud_group=self._pointcloud_receive_group
        self.create_subscription(PointCloud2, points_topic, self.receive_pointcloud, cloud_qos,
                                 callback_group=cloud_group)
        if self.pointcloud_processing_rate>0.:
            self._pointcloud_timer=self.create_timer(1./self.pointcloud_processing_rate,self.process_pending_pointcloud)
        if bool(self.get_parameter('independent_odometry_reception').value):
            # This callback only queues immutable ROS messages. All planner state
            # and history updates remain in the default, mutually exclusive group.
            self._pending_odometry = deque(maxlen=128)
            self._odometry_group = MutuallyExclusiveCallbackGroup()
            self.create_subscription(Odometry, odom_topic, self.receive_odometry, 1,
                                     callback_group=self._odometry_group)
        else:
            self.create_subscription(Odometry, odom_topic, self.odom_callback, 1)
        self.create_subscription(PoseStamped, goal_topic, self.goal_callback, 10)
        self.create_subscription(Path, initial_path_topic, self.initial_path_callback, 10)
        if self.use_live_global_map:
            live_map_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/neupan_map', self.live_map_callback, live_map_qos)
            self.create_timer(.5, self.process_live_global_map)

        self.cmd_pub = self.create_publisher(
            ChassisCmd, f'/{self.robot_ns}/robot_base/chassis_cmd', 10)
        if self.chassis_mode == 'follow_gimbal':
            self.create_subscription(Gimbal, f'/{self.robot_ns}/robot_base/gimbal_state',
                                     self.gimbal_state_callback, 10)
        self.mapping_observations_pub = None
        self.scene_cloud_pub = self.create_publisher(PointCloud2, '/neupan_scene_cloud', 2)
        self._scene_cloud_at = 0.
        if bool(self.get_parameter('publish_mapping_observations').value):
            self.mapping_observations_pub = self.create_publisher(
                PointCloud2, '/neupan_mapping_observations', 10)

        if self.vis:
            map_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.global_map_pub = self.create_publisher(
                OccupancyGrid, '/neupan_global_map', map_qos)
            self._publish_global_map()
            self.plan_pub = self.create_publisher(Path, '/neupan_plan', 10)
            self.ref_state_pub = self.create_publisher(Path, '/neupan_ref_state', 10)
            self.initial_path_pub = self.create_publisher(Path, '/neupan_initial_path', 10)
            self.global_path_pub = self.create_publisher(Path, '/neupan_global_path', 10)
            self.goal_pub = self.create_publisher(PoseStamped, '/neupan_goal', 10)
            self.cloud_pub = self.create_publisher(PointCloud2, '/neupan_obstacles', 10)
            self.dune_marker_pub = self.create_publisher(MarkerArray, '/dune_point_markers', 10)
            self.nrmp_marker_pub = self.create_publisher(MarkerArray, '/nrmp_point_markers', 10)
            self.robot_marker_pub = self.create_publisher(Marker, '/robot_marker', 10)

        self.guide_pub = self.create_publisher(PoseStamped, '/neupan_guide', 10)
        self.status_pub = self.create_publisher(String, '/neupan_status', 10)
        self.create_subscription(Empty, '/neupan_cancel', self.cancel_callback, 10)
        self.create_subscription(String, '/neupan_set_params', self.set_params_callback, 10)
        self.create_subscription(String, '/neupan_set_map', self.set_map_callback, 10)

        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.tf_static_broadcaster = StaticTransformBroadcaster(self)
            self._broadcast_static_tf()
            # The Gazebo stack publishes the robot TF on the namespaced topics
            # (/<ns>/tf, /<ns>/tf_static); RViz listens on the global ones, so relay
            # them to complete the tree map -> odom -> base_footprint -> links.
            if bool(self.get_parameter('relay_robot_tf').value):
                self._tf_relay_pub = self.create_publisher(TFMessage, '/tf', 100)
                # /tf_static is latched: tf2 listeners subscribe with TRANSIENT_LOCAL
                static_qos = QoSProfile(
                    depth=100,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE,
                )
                self._tf_static_relay_pub = self.create_publisher(
                    TFMessage, '/tf_static', static_qos)
                self.create_subscription(TFMessage, f'/{self.robot_ns}/tf',
                                         self._relay_tf, 100)
                # the namespaced tf_static topic is latched: match its durability or the
                # already published transforms are never delivered
                self.create_subscription(TFMessage, f'/{self.robot_ns}/tf_static',
                                         self._relay_static_tf, static_qos)

        period = 1.0 / max(1.0, float(self.get_parameter('control_rate').value))
        self.timer = self.create_timer(period, self.control_loop)
        self._status_timer = self.create_timer(1.0 / self.status_rate, self.publish_status)

        # ---------------------------- start-up -------------------------------- #
        if len(self.planner.waypoints) > 0:
            self.get_logger().info(
                f'planner has {len(self.planner.waypoints)} initial waypoints; '
                'the reference path will start at the robot pose')
        else:
            self.get_logger().info('no initial waypoints; waiting for a goal')

        startup_goal = list(self.get_parameter('startup_goal').value)
        self.startup_goal = None
        if len(startup_goal) == 3 and startup_goal[0] > -90.0:
            self.startup_goal = np.array(startup_goal, dtype=float).reshape(3, 1)

        self.get_logger().info(
            f'NeuPAN bridge ready: omni={self.omni} box=({self.box_length:.2f}x'
            f'{self.box_width:.2f}x{self.box_height:.2f}) z_robot={self.z_robot:.2f} '
            f'lidar_height={"auto" if self.lidar_height <= 0 else self.lidar_height}')

    # ------------------------------------------------------------------ #
    # TF
    # ------------------------------------------------------------------ #
    def _broadcast_static_tf(self):
        """map -> odom: identity, i.e. the odometry already lives in the map frame."""
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.rotation.w = 1.0
        self.tf_static_broadcaster.sendTransform(tf)

    def _relay_tf(self, msg: TFMessage):
        self._tf_relay_pub.publish(msg)

    def _relay_static_tf(self, msg: TFMessage):
        self._tf_static_relay_pub.publish(msg)

    def _broadcast_robot_tf(self):
        if self.robot_odom is None or not self.publish_tf:
            return
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = float(self.robot_odom[0, 0])
        tf.transform.translation.y = float(self.robot_odom[1, 0])
        if hasattr(self,'robot_position3d'):
            q = self.robot_quaternion
            offset = float(self.get_parameter('chassis_clearance').value)
            base = self.robot_position3d-rotation_matrix(q)@np.array([0.,0.,offset])
            tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = map(float,base)
            tf.transform.rotation = Quaternion(x=float(q[0]),y=float(q[1]),z=float(q[2]),w=float(q[3]))
        else:
            tf.transform.translation.z = 0.0
            tf.transform.rotation = yaw_to_quat(float(self.robot_odom[2, 0]))
        self.tf_broadcaster.sendTransform(tf)

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def receive_odometry(self, msg):
        self._pending_odometry.append(msg)

    def _consume_pending_odometry(self):
        pending = getattr(self, '_pending_odometry', None)
        if pending is None:return
        # Bounded drain; the receiver may append while this group is busy.
        for _ in range(len(pending)):
            if pending:self.odom_callback(pending.popleft())

    def odom_callback(self, msg: Odometry):
        pose = msg.pose.pose
        position3 = np.array([pose.position.x,pose.position.y,pose.position.z],dtype=float)
        try:
            quaternion = unit_quaternion([pose.orientation.x,pose.orientation.y,
                                          pose.orientation.z,pose.orientation.w])
        except ValueError:
            return
        if not np.isfinite(position3).all():
            return
        self.robot_position3d,self.robot_quaternion = position3,quaternion
        yaw = quat_to_yaw(pose.orientation)
        # map -> odom is identity for now (the Gazebo odometry is already world based);
        # a real localization stack would publish map -> odom itself.
        self.robot_odom = np.array([pose.position.x, pose.position.y, yaw]).reshape(3, 1)
        self.robot_state = self.robot_odom.copy()
        twist = msg.twist.twist.linear
        self.robot_speed = math.hypot(twist.x, twist.y)
        self.robot_yaw_rate=float(msg.twist.twist.angular.z)
        c, s = math.cos(yaw), math.sin(yaw)
        self.robot_velocity_world = np.array([c * twist.x - s * twist.y,
                                              s * twist.x + c * twist.y])
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self._scan_pose_history and stamp<self._scan_pose_history[-1][0]:
            self._scan_pose_history.clear()
            self._scan_pose3d_history.clear()
        self._scan_pose_history.append((stamp,pose.position.x,pose.position.y,yaw,
            *self.robot_velocity_world,float(msg.twist.twist.angular.z)))
        angular = msg.twist.twist.angular
        self._scan_pose3d_history.append((stamp,*position3,*quaternion,
            twist.x,twist.y,twist.z,angular.x,angular.y,angular.z))
        self._pose_history.append((time.time(), pose.position.x, pose.position.y))

    def goal_callback(self, msg: PoseStamped):
        if self.robot_state is None:
            self.get_logger().warn('no robot state yet, ignoring goal')
            return
        goal = np.array([[msg.pose.position.x],
                         [msg.pose.position.y],
                         [quat_to_yaw(msg.pose.orientation)]]).reshape(3, 1)
        if self.goal is not None and not self.failed and np.allclose(goal, self.goal, atol=1e-4):
            return  # goal delivery retries must not restart a long map search
        try:
            self.set_goal(goal)
        except Exception as exc:
            self.get_logger().error(f'cannot set the goal: {exc!r}')

    def cancel_callback(self, _msg: Empty):
        """Stop planning and drop the current goal (web UI "stop" button)."""
        self.goal = None
        self.arrived = True          # the control loop publishes zero velocity
        self.failed = False
        self._detour_attempts = 0
        self._stuck_since = None
        self._stop_since = None
        self._stalled_since = None
        self._escape = None
        self._pose_history.clear()
        self._cmd_history.clear()
        self._last_event = 'cancelled by user'
        self._follow_suspended = True
        self.planner.reset()
        self._publish_stop()
        self.get_logger().info('cancelled: goal cleared, robot stopped')

    def live_map_callback(self, msg):
        # Keep one latest map. Expensive distance fields never accumulate in
        # the subscription queue or compete with the odometry receive thread.
        self._pending_global_map = msg

    def process_live_global_map(self):
        msg = self._pending_global_map
        if msg is None or time.monotonic()-self._live_global_map_at < 1.:
            return
        self._pending_global_map = None
        if GlobalPlanner is None:
            self.get_logger().warn('live global planner dependencies unavailable', throttle_duration_sec=5.)
            return
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn('ignored live map with incompatible frame', throttle_duration_sec=5.)
            return
        info = msg.info
        q = info.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z) > 1e-6 or abs(abs(q.w)-1.) > 1e-6:
            self.get_logger().warn('ignored rotated live map origin', throttle_duration_sec=5.)
            return
        if info.width <= 0 or info.height <= 0 or len(msg.data) != info.width*info.height:
            return
        cells = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        geometry = (float(info.resolution), float(info.origin.position.x),
                    float(info.origin.position.y), info.width, info.height)
        if geometry == self._live_global_geometry and np.array_equal(cells, self._live_global_cells):
            return
        try:
            planner = GlobalPlanner.from_occupancy_grid(cells, geometry[0], geometry[1:3],
                inflation_radius=float(self.get_parameter('inflation_radius').value),
                preferred_clearance=float(self.get_parameter('route_preferred_clearance').value),
                downsample_interval=float(self.get_parameter('map_waypoint_interval').value),
                unknown_is_obstacle=bool(self.get_parameter('global_unknown_is_obstacle').value))
        except (ValueError, ImportError) as exc:
            self.get_logger().warn(f'cannot use live map: {exc}', throttle_duration_sec=5.)
            return
        first = self.global_planner is None
        self.global_planner = planner
        self._live_global_cells = cells.copy()
        self._live_global_geometry = geometry
        self._live_global_map_at = time.monotonic()
        self._publish_global_map()
        if first:
            self.get_logger().info('global planner now uses current /neupan_map; confirmed walls persist')
        if self.goal is None or self._manual_path or self.failed or self.arrived:
            return
        route = self._avoid_route or self._map_route
        if route and self.robot_state is not None:
            nearest = int(np.argmin(np.linalg.norm(np.asarray(route)[:, :2]-self.robot_state[:2, 0], axis=1)))
            ahead = [self.robot_state[:2, 0]] + [np.asarray(p)[:2] for p in route[nearest:]]
            if all(planner.segment_free(a, b) for a, b in zip(ahead[:-1], ahead[1:])):
                return
        self._map_route = self._avoid_route = None
        self._unfreeze_route('live map changed on route')
        self._publish_stop(force_velocity=True, reason='live_map_route_blocked')
        if not self._update_reference_path(reason='live map updated', force=True):
            self.failed = True
            self._last_event = 'live map has no traversable route; send a new goal'

    def set_map_callback(self, msg: String):
        """Load (or unload) a static map for the global planner at runtime."""
        path = msg.data.strip()
        if not path:
            self.global_planner = None
            self._map_route = self._avoid_route = None
            self._last_event = 'global map disabled'
            self.get_logger().info('global map disabled')
            return
        resolved = resolve_path(path, CUR_DIR)
        if GlobalPlanner is None:
            self.get_logger().warn('global planner unavailable (PIL/scipy missing)')
            return
        if not os.path.exists(resolved):
            self.get_logger().warn(f'global map not found: {resolved}')
            return
        # Map selection is published repeatedly by the web/test clients while
        # they wait for the acknowledgement. Rebuilding the distance field for
        # an already active map blocks the control callback and makes point
        # clouds appear stale.
        current = getattr(self, 'global_planner', None)
        if current is not None and os.path.abspath(str(getattr(current, 'map_yaml_path', ''))) == resolved:
            return
        try:
            self.global_planner = GlobalPlanner(
                resolved,
                unknown_is_obstacle=bool(self.get_parameter('global_unknown_is_obstacle').value),
                inflation_radius=float(self.get_parameter('inflation_radius').value),
                preferred_clearance=float(self.get_parameter('route_preferred_clearance').value),
                downsample_interval=float(self.get_parameter('map_waypoint_interval').value))
        except Exception as exc:  # pragma: no cover - bad map file
            self.get_logger().warn(f'cannot load {resolved}: {exc}')
            return
        self._last_event = f'global map loaded: {os.path.basename(resolved)}'
        self._map_route = self._avoid_route = None
        self.get_logger().info(
            f'global map loaded: {resolved} '
            f'({self.global_planner.width}x{self.global_planner.height} cells)')
        self._publish_global_map()
        if self.goal is not None:
            self._update_reference_path(reason='map loaded', force=True)

    def set_params_callback(self, msg: String):
        """Live tuning from the web UI: {"q_s": 4, ...} or {"reset": true}."""
        try:
            payload = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn('invalid /neupan_set_params payload (expected JSON)')
            return
        if not isinstance(payload, dict):
            return
        if payload.get('reset'):
            self._apply_params(dict(self.adjust_defaults), ref_speed=self.ref_speed_default)
            self._apply_live_params(dict(getattr(self, 'live_defaults', {})))
            self._last_event = 'parameters reset to the defaults'
            self.get_logger().info('all planner parameters reset to the defaults')
            return
        values = {}
        for name in self.adjust_names:
            if name in payload:
                try:
                    values[name] = float(payload[name])
                except (TypeError, ValueError):
                    continue
        ref_speed = payload.get('ref_speed')
        self._apply_params(values, ref_speed=float(ref_speed) if ref_speed is not None else None)
        live = self._apply_live_params(payload)
        if live:
            shown = ', '.join(f'{k}={v:g}' if not isinstance(v, bool) else f'{k}={v}'
                              for k, v in sorted(live.items()))
            self._last_event = f'params updated: {shown}'
            self.get_logger().info(f'live parameters: {shown}')

    def _apply_live_params(self, payload):
        changed = {}
        for name, kind in self.live_param_kinds:
            if name not in payload:
                continue
            raw = payload[name]
            try:
                value = bool(raw) if kind is bool else float(raw)
            except (TypeError, ValueError):
                continue
            if name == 'align_yaw' and value and getattr(self, 'chassis_mode', 'velocity') == 'follow_gimbal':
                self.get_logger().warn('align_yaw cannot override follow_gimbal heading')
                continue
            if name == 'collision_threshold':
                self.planner.collision_threshold = float(value)
            else:
                setattr(self, name, value)
            if name in ('freeze_route', 'guidance_mode'):
                self._unfreeze_route(f'live parameter {name}')
            changed[name] = value
        return changed

    def _apply_params(self, values, ref_speed=None):
        if values:
            try:
                self.planner.update_adjust_parameters(**values)
                self.adjust_current.update(values)
            except Exception as exc:  # pragma: no cover - cvxpy/torch guard
                self.get_logger().warn(f'cannot update {list(values)}: {exc}')
        if ref_speed is not None:
            self.base_ref_speed = max(0.1, float(ref_speed))
            self.planner.set_reference_speed(self.base_ref_speed)
            self._current_ref_speed = self.base_ref_speed
        shown = ', '.join(f'{k}={v:g}' for k, v in sorted(self.adjust_current.items()))
        speed = '' if ref_speed is None else f', ref_speed={self.base_ref_speed:g}'
        self._last_event = f'params updated: {shown}{speed}'
        self.get_logger().info(f'planner parameters: {shown}{speed}')

    def initial_path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            return
        waypoints = [np.array([[p.pose.position.x],
                               [p.pose.position.y],
                               [quat_to_yaw(p.pose.orientation)]]).reshape(3, 1)
                     for p in msg.poses]
        self._unfreeze_route('external initial path')
        warm_controls = self.planner.cur_vel_array.copy()
        self.planner.update_initial_path_from_waypoints(waypoints)
        self.planner.reset()
        if self.planner.robot.omni_cartesian:
            self.planner.cur_vel_array = warm_controls
        self.arrived = False
        self.failed = False
        self._escape = None
        self._recoveries = 0
        self._got_goal = True
        self._manual_path = True
        self._follow_suspended = False
        self._stuck_since = self._stalled_since = self._stop_since = None
        self._pose_history.clear()
        self._cmd_history.clear()
        self._last_event = f'external reference path ({len(waypoints)} waypoints)'
        self.get_logger().info(
            f'external reference path ({len(waypoints)} waypoints); '
            'automatic replanning is suspended until the next goal')
        if len(waypoints) > 0:
            self.goal = waypoints[-1]

    def set_goal(self, goal: np.ndarray):
        """Set a new goal and build the reference path towards it."""
        planning_started=time.perf_counter()
        self.goal = goal
        self._manual_path = False      # a new goal returns to automatic planning
        self._follow_suspended = False
        self.arrived = False
        self._got_goal = True
        self.failed = False
        self._detour_attempts = 0
        self._recoveries = 0
        self._escape = None
        self._guide = None
        self._stuck_since = self._stalled_since = self._stop_since = None
        self._pose_history.clear()
        self._cmd_history.clear()
        self._reference_goal = goal.copy()
        self._map_route = None
        self._avoid_route = None
        self._dynamic_blocked_since = None
        self._last_event = f'new goal ({goal[0, 0]:.2f}, {goal[1, 0]:.2f})'
        self._publish_stop()
        self.publish_status()  # acknowledge before the synchronous PGM search
        self.get_logger().info(
            f'new goal ({goal[0, 0]:.2f}, {goal[1, 0]:.2f}, {goal[2, 0]:.2f})')
        if not self._update_reference_path(reason='new goal', force=True):
            self.failed = True
            self._last_event = 'no traversable path to requested goal'
            self._publish_stop()
        self.planner.reset()
        self._goal_plan_ms=(time.perf_counter()-planning_started)*1000.

    # ------------------------------------------------------------------ #
    # Reference path: the "global" constraint, planned on the rolling grid
    # ------------------------------------------------------------------ #
    def _carrot_candidates(self, start_xy, goal_xy):
        """Targets the local A* may aim at: the goal itself when close, else carrots."""
        dx = goal_xy[0] - start_xy[0]
        dy = goal_xy[1] - start_xy[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-3:
            return []
        bearing = math.atan2(dy, dx)
        if distance <= self.local_lookahead:
            return [(goal_xy, 0.0)]
        reach = self.local_lookahead
        out = []
        for offset in (0.0, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79, 1.05, -1.05,
                       1.31, -1.31, 1.57, -1.57, 1.83, -1.83, 2.09, -2.09, 2.62, -2.62):
            out.append(((start_xy[0] + reach * math.cos(bearing + offset),
                         start_xy[1] + reach * math.sin(bearing + offset)), offset))
        return out

    def _segment_clear(self, a, b, step=0.3, inflation=None):
        """True when the straight segment a->b is free on the rolling grid."""
        if self.local_grid is None:
            return True
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        step = min(step, self.local_grid.resolution * .25)
        steps = max(2, int(math.ceil(length / step)))
        pts = [(a[0] + (b[0] - a[0]) * t / steps, a[1] + (b[1] - a[1]) * t / steps)
               for t in range(steps + 1)]
        return bool(self.local_grid.free_mask(pts, self.local_inflation if inflation is None else inflation).all())

    def _clearance(self):
        """Distance (m) from every grid cell to the nearest observed obstacle (cached)."""
        if self.local_grid is None:
            return None
        cache = getattr(self, '_clearance_cache', None)
        if cache is None or (time.time() - cache[1]) > 0.5:
            cache = (self.local_grid.clearance(), time.time())
            self._clearance_cache = cache
        return cache[0]

    def _vfh_heading(self, start_xy, goal_xy):
        """Greedy "gap" heading (VFH style): non-optimal, cheap, made for real time.

        For every direction it measures how far the robot can go before hitting an
        obstacle (on the rolling grid), then picks the direction that balances
        "towards the goal", "free space ahead" and "close to the current heading".
        No global optimum is computed on purpose: the local planner keeps the final say
        and the guidance only has to avoid dead ends.
        """
        if self.local_grid is None:
            return None
        clearance = self._clearance()          # metres to the nearest obstacle per cell
        grid = self.local_grid
        res = grid.resolution
        reach = self.vfh_range
        gx0, gy0 = grid.world_to_grid(start_xy)
        if not grid.in_bounds(gx0, gy0):
            return None
        bearing_goal = math.atan2(goal_xy[1] - start_xy[1], goal_xy[0] - start_xy[0])
        prev = self._guide[2] if self._guide is not None else bearing_goal
        n = max(16, self.vfh_sectors)
        steps = int(reach / res)
        best = None
        fallback = None
        for i in range(n):
            ang = -math.pi + i * (2.0 * math.pi / n)
            ca, sa = math.cos(ang), math.sin(ang)
            free = 0.0
            for k in range(1, steps + 1):
                r = k * res
                cx = int(gx0 + r * ca / res)
                cy = int(gy0 + r * sa / res)
                if not grid.in_bounds(cx, cy):
                    break
                if clearance[cy, cx] < max(0.25, res * 1.5):
                    break
                free = r
            score = (self.vfh_w_goal * math.cos(ang - bearing_goal)
                     + self.vfh_w_clear * (free / reach)
                     + self.vfh_w_smooth * math.cos(ang - prev))
            if fallback is None or score > fallback[0]:
                fallback = (score, ang, free)
            if free >= self.vfh_clearance and (best is None or score > best[0]):
                best = (score, ang, free)
        chosen = best or fallback
        if chosen is None:
            return None
        self._vfh_debug = (math.degrees(chosen[1]), round(chosen[2], 2), round(chosen[0], 2),
                           best is not None)
        return chosen[1]

    def _guide_direction(self, start_xy, goal_xy):
        """Preferred heading for the next metres: direct if free, else advised.

        This is the "guidance only" behaviour: the global layer answers one question -
        *which way should the robot roughly go* - instead of handing over a route.
        The advice comes from (in order) the straight bearing, the A* bearing on the
        static map, the A* bearing on the rolling grid, and finally a gap search.
        """
        dx = goal_xy[0] - start_xy[0]
        dy = goal_xy[1] - start_xy[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-3:
            return None
        bearing = math.atan2(dy, dx)
        reach = min(self.guide_lookahead, distance)
        direct = (start_xy[0] + reach * math.cos(bearing),
                  start_xy[1] + reach * math.sin(bearing))

        # 1. the original (straight) intention, if it is actually free
        if self._segment_clear(start_xy, direct):
            return bearing

        # 2. greedy VFH gap search: cheap, reactive, "good enough" (not optimal)
        vfh = self._vfh_heading(start_xy, goal_xy)
        if vfh is not None:
            target = (start_xy[0] + reach * math.cos(vfh), start_xy[1] + reach * math.sin(vfh))
            if self._segment_clear(start_xy, target):
                return vfh

        # 2. let a global map / the rolling grid suggest a direction
        for planner, label in ((self.global_planner, 'map'), (self.local_grid, 'grid')):
            if planner is None:
                continue
            try:
                if label == 'map':
                    path = planner.plan(start_xy, goal_xy)
                else:
                    path = planner.plan(start_xy, goal_xy, self.local_inflation)
            except Exception:  # pragma: no cover - planner specific failure
                path = None
            if not path:
                continue
            # bearing of the planned route ~1.5 m ahead
            for point in path:
                px, py = float(point[0]), float(point[1])
                if math.hypot(px - start_xy[0], py - start_xy[1]) >= 1.5:
                    adv = math.atan2(py - start_xy[1], px - start_xy[0])
                    gx = start_xy[0] + reach * math.cos(adv)
                    gy = start_xy[1] + reach * math.sin(adv)
                    if self._segment_clear(start_xy, (gx, gy)):
                        return adv
                    break

        # 3. gap search around the direct bearing
        for offset in (0.35, -0.35, 0.7, -0.7, 1.05, -1.05, 1.4, -1.4, 1.75, -1.75,
                       2.1, -2.1, 2.45, -2.45, 2.8, -2.8):
            angle = bearing + offset
            target = (start_xy[0] + reach * math.cos(angle),
                      start_xy[1] + reach * math.sin(angle))
            if self._segment_clear(start_xy, target):
                return angle
        return bearing

    def _trim_window(self, waypoints, window):
        """Keep only the first ``window`` metres of a reference path.

        The route is a *guide*, not a rail: following it beyond the next few metres
        would lock the robot to a plan made from stale observations.  The window slides
        with the robot, so the far part of the route is re-planned as it advances.
        """
        if window <= 0 or len(waypoints) < 3:
            return waypoints
        kept = [waypoints[0]]
        travelled = 0.0
        for prev, cur in zip(waypoints[:-1], waypoints[1:]):
            travelled += math.hypot(float(cur[0, 0]) - float(prev[0, 0]),
                                    float(cur[1, 0]) - float(prev[1, 0]))
            kept.append(cur)
            if travelled >= window:
                break
        return kept if len(kept) >= 2 else waypoints

    def _guided_waypoints(self, goal):
        """Reference = two points: the robot and a short guidance point (soft hint)."""
        start = self.robot_state
        start_xy = (float(start[0, 0]), float(start[1, 0]))
        goal_xy = (float(goal[0, 0]), float(goal[1, 0]))
        now = time.time()

        bearing = None
        if self._guide is not None:
            bearing = self._guide[2]
        # refresh the advice only when it is stale or clearly different (hysteresis)
        new_bearing = self._guide_direction(start_xy, goal_xy)
        if new_bearing is None:
            return None, 'direct'
        if (bearing is None
                or (now - self._guide_at) > self.guide_update_interval
                and abs(math.atan2(math.sin(new_bearing - bearing),
                                   math.cos(new_bearing - bearing))) > self.guide_min_turn):
            bearing = new_bearing
            self._guide_at = now
        reach = min(self.guide_lookahead, math.hypot(goal_xy[0] - start_xy[0],
                                                     goal_xy[1] - start_xy[1]))
        target = (start_xy[0] + reach * math.cos(bearing),
                  start_xy[1] + reach * math.sin(bearing))
        self._guide = (target[0], target[1], bearing)
        if self.vis:
            self._publish_guide()
        waypoints = [
            np.array([[start_xy[0]], [start_xy[1]], [float(start[2, 0])]]).reshape(3, 1),
            np.array([[target[0]], [target[1]], [bearing]]).reshape(3, 1),
        ]
        return waypoints, 'guidance'

    def _local_plan(self, start_xy, goal_xy):
        """A* reference towards the goal on the rolling occupancy grid.

        The grid is inflated by ``local_inflation`` (robot radius + margin), so gaps
        narrower than the robot are *not* traversable for the planner: that is the
        global constraint that stops the robot from trying to squeeze between two
        boards.  Only ``local_lookahead`` metres are planned ahead - long plans through
        unobserved space can pick absurd detours - and the carrot is rotated when the
        direct bearing is blocked, which yields a feasible corridor around wide
        obstacles instead of a path through them.
        """
        if self.local_grid is None:
            return None
        dx = goal_xy[0] - start_xy[0]
        dy = goal_xy[1] - start_xy[1]
        distance = math.hypot(dx, dy)

        # Prefer one stable plan to the goal: replanning short carrots every second
        # makes the reference jitter and the robot zig-zags.  A plan is accepted when
        # it is not an absurd detour through unobserved space.
        preferred=max(self.local_inflation,getattr(self,'route_preferred_clearance',0.))
        radii=list(dict.fromkeys([preferred,self.local_inflation]))
        for radius in radii:
            path = self.local_grid.plan(start_xy, goal_xy, radius)
            if path:
                length = _path_length(path)
                if length <= max(2.0 * distance + 2.0, distance + 4.0):
                    return self._smooth_path(path,inflation=radius)

        # Fallback: a short carrot, retaining physical feasibility in tight spaces.
        for radius in radii:
            for target, _offset in self._carrot_candidates(start_xy, goal_xy):
                path = self.local_grid.plan(start_xy, target, radius)
                if path:
                    return self._smooth_path(path,inflation=radius)
        return None

    def _smooth_path(self, path, iterations=2, spacing=0.35, inflation=None):
        """Chaikin-smooth and decimate an A* polyline so NeuPAN tracks a calm reference."""
        pts = np.array([[float(p[0]), float(p[1])] for p in path], dtype=float)
        if len(pts) < 3:
            return path
        for _ in range(iterations):
            new_pts = [pts[0]]
            for a, b in zip(pts[:-1], pts[1:]):
                new_pts.append(0.75 * a + 0.25 * b)
                new_pts.append(0.25 * a + 0.75 * b)
            new_pts.append(pts[-1])
            pts = np.array(new_pts)
        kept = [pts[0]]
        for p in pts[1:-1]:
            if np.linalg.norm(p - kept[-1]) >= spacing:
                kept.append(p)
        if np.linalg.norm(pts[-1] - kept[-1]) > 1e-3:
            kept.append(pts[-1])
        # Rounding and decimation can cut across an inflated obstacle corner.
        # Preserve the original feasible A* polyline when that happens.
        if not all(self._segment_clear(a, b, inflation=inflation) for a, b in zip(kept[:-1], kept[1:])):
            return path
        out = []
        for i, p in enumerate(kept):
            if i < len(kept) - 1:
                nxt = kept[i + 1]
                yaw = math.atan2(float(nxt[1] - p[1]), float(nxt[0] - p[0]))
            elif out:
                yaw = out[-1][2]
            else:
                yaw = 0.0
            out.append([float(p[0]), float(p[1]), yaw])
        return out

    def _build_waypoints(self, goal: np.ndarray):
        """Return (waypoints, source) for the reference path towards ``goal``."""
        self._last_full_route = None
        if getattr(self, 'use_live_global_map', False) and self.global_planner is None:
            return None, 'waiting for current live map'
        start = self.robot_state
        start_xy = (float(start[0, 0]), float(start[1, 0]))
        goal_xy = (float(goal[0, 0]), float(goal[1, 0]))

        if self.guidance_mode:
            # "guidance only": a short, soft reference that hints the direction
            waypoints, source = self._guided_waypoints(goal)
            if waypoints is not None:
                return waypoints, source

        path = None
        source = 'straight line'
        # A static map (SLAM / map_server) is the strongest "global constraint": plan the
        # whole route on it first and let the local grid only handle dynamic obstacles.
        if self.global_planner is not None:
            if self._map_route is None:
                self._map_route = self.global_planner.plan(start_xy, goal_xy)
            if not self._map_route:
                return None, 'PGM has no traversable route'
            if self._map_route:
                active_route = self._avoid_route or self._map_route
                route = np.asarray(active_route)[:, :2]
                idx = int(np.argmin(np.linalg.norm(route - np.asarray(start_xy), axis=1)))
                # Join ahead of the closest sample, never point back at an old
                # reference start.  Validate the join against the PGM itself.
                join = None
                distance = (self._avoid_distance if self._avoid_route else getattr(self.global_planner,'route_distance',None))
                for candidate in range(idx, min(len(route), idx + 5)):
                    if self.global_planner.segment_free(start_xy, route[candidate], distance=distance):
                        join = candidate
                if join is None:
                    return None, 'no safe join to the cached PGM/live route'
                path = [[*start_xy, float(start[2, 0])]] + list(active_route[join:])
                self._last_full_route = active_route
            source = 'global shortest path (map)'
            if self._avoid_route:
                source += ' + live local detour'
        if path is None and self.use_local_planner and self.local_grid is not None:
            path = self._local_plan(start_xy, goal_xy)
            source = 'local A*'

        if path:
            # keep the full route: the frozen-route logic below needs the whole line,
            # not only the guide window that NeuPAN actually tracks
            self._last_full_route = [(float(p[0]), float(p[1])) for p in path]
            waypoints = [np.array([[x], [y], [yaw]]).reshape(3, 1) for x, y, yaw in path]
            # a local plan ends on a carrot: do NOT jump straight to the goal from
            # there, the segment to the goal is replanned when the carrot is reached
            return self._trim_window(waypoints, self.guide_window), source
        return None, source

    def _maybe_dynamic_detour(self):
        """Supply a stable side only for a persistent, unmodelled blockage.

        A symmetric obstacle directly on a straight reference has no preferred
        side in MPC.  Repair a short segment inside the PGM free space, then let
        NeuPAN choose the actual trajectory and clearance.  Far guidance stays
        fixed, and small/offset obstacles remain entirely NeuPAN's job.
        """
        now = time.monotonic()
        if (self._manual_path or self.global_planner is None or not self._map_route
                or self.obstacle_points is None or now - self._dynamic_check_at < 0.5):
            return
        self._dynamic_check_at = now
        cloud = self.obstacle_points
        cloud = cloud[:, (cloud[2] > self.ground_clearance) & (cloud[2] < self.box_height + .20)]
        if cloud.shape[1] < 3:
            return
        gp = self.global_planner
        xy = cloud[:2].T
        ij = np.floor((xy - gp.origin) / gp.resolution).astype(int)
        gx, gy = ij.T
        valid = (gx >= 0) & (gx < gp.width) & (gy >= 0) & (gy < gp.height)
        xy, gx, gy = xy[valid], gx[valid], gy[valid]
        # Known static surfaces already shaped the global route.  A small map /
        # sensor mismatch must not trigger continuous dynamic replanning.
        xy = xy[gp.distance[gp.height - 1 - gy, gx] > .20]
        if len(xy) < 3:
            self._dynamic_blocked_since = None
            return
        # Detection, planning and route joins must share the MPC envelope.
        # Checking only raw returns can call a .74 m gap clear even though
        # padding places the reference inside a live obstacle's keep-out band.
        padded = gp.expand_unknown_points(
            np.vstack([xy.T, np.full(len(xy), self.z_robot)]),
            padding=float(self.get_parameter('unknown_obstacle_padding').value),
            z_robot=self.z_robot)
        xy = padded[:2].T
        robot = self.robot_state[:2, 0]
        near = np.linalg.norm(xy - robot, axis=1)
        path = self.planner.initial_path
        idx = self.planner.ipath.point_index
        ahead = np.array([p[:2, 0] for p in path[idx:]])
        ranges = np.linalg.norm(ahead - robot, axis=1)
        ahead = ahead[(ranges > .6) & (ranges < 3.0)]
        blocked = (len(ahead) and np.min(np.linalg.norm(ahead[:, None] - xy[None, :], axis=2))
                   < max(.1, gp.inflation_radius - gp.resolution)
                   and np.min(near) < 2.4)
        if not blocked:
            self._dynamic_blocked_since = None
            return
        if self._dynamic_blocked_since is None:
            self._dynamic_blocked_since = now
            return
        if now - self._dynamic_blocked_since < .3:
            return
        route = self._avoid_route or self._map_route
        route_xy = np.asarray(route)[:, :2]
        nearest = int(np.argmin(np.linalg.norm(route_xy - robot, axis=1)))
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route_xy[nearest:], axis=0), axis=1))]
        extra = xy[near < 8.0]
        # The map search is synchronous.  Do not hold the old forward command
        # while callbacks cannot process a newly discovered obstruction.
        self._publish_stop(reason='planning_live_detour')
        detour = None
        for reach in (5.0, 8.0):
            anchor = min(len(route)-1, nearest + int(np.searchsorted(arc, reach)))
            detour = gp.plan(robot, route_xy[anchor], extra_points=extra)
            if detour and len(detour) > 2:
                break
        self._dynamic_check_at = time.monotonic()
        if detour and len(detour) > 2:
            self._avoid_route = detour + list(route[anchor+1:])
            self._avoid_distance = gp.fused_distance(extra)
            self._dynamic_blocked_since = None
            self._last_event = 'local detour around an obstacle absent from PGM'
            self._update_reference_path(reason='live blockage', force=True)

    def _direction_at(self, points, distance=2.0):
        """Bearing from the robot to the first path point at least ``distance`` away."""
        rx, ry = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
        for p in points:
            dx, dy = float(p[0]) - rx, float(p[1]) - ry
            if math.hypot(dx, dy) >= distance:
                return math.atan2(dy, dx)
        return None

    def _same_direction(self, waypoints, tolerance_deg=20.0):
        """True when the new plan leaves in (almost) the same direction as the old one."""
        cur = self.planner.initial_path
        if cur is None or len(waypoints) < 2:
            return False
        new_bearing = self._direction_at([(w[0, 0], w[1, 0]) for w in waypoints])
        cur_bearing = self._direction_at([(p[0, 0], p[1, 0]) for p in cur])
        if new_bearing is None or cur_bearing is None:
            return False
        diff = abs(math.atan2(math.sin(new_bearing - cur_bearing),
                              math.cos(new_bearing - cur_bearing)))
        return diff < math.radians(tolerance_deg)

    def _project_on_route(self, route, x, y):
        """Index/distance of the closest point on a frozen route."""
        best_i, best_d = 0, float('inf')
        for i, (px, py) in enumerate(route):
            d = math.hypot(px - x, py - y)
            if d < best_d:
                best_i, best_d = i, d
        return best_i, best_d

    def _route_waypoints(self, points):
        """Turn (x, y) route points into (3, 1) waypoints, starting at the robot."""
        start = self.robot_state
        xy = [(float(start[0, 0]), float(start[1, 0]))]
        for px, py in points:
            px, py = float(px), float(py)
            if math.hypot(px - xy[-1][0], py - xy[-1][1]) < 1e-3:
                continue
            xy.append((px, py))
        if len(xy) < 2:
            return None
        out = []
        for i, (px, py) in enumerate(xy):
            if i == 0:
                yaw = float(start[2, 0])
            elif i < len(xy) - 1:
                yaw = math.atan2(xy[i + 1][1] - py, xy[i + 1][0] - px)
            else:
                yaw = out[-1][2] if out else float(start[2, 0])
            out.append([px, py, yaw])
        waypoints = [np.array([[x], [y], [yaw]]).reshape(3, 1) for x, y, yaw in out]
        return self._trim_window(waypoints, self.guide_window)

    def _frozen_waypoints(self):
        """Reference from the frozen route, refreshing only the near-end window.

        The far part of the route is locked when the goal is accepted; the first
        ``freeze_window`` metres are re-planned on the live rolling grid so a dynamic
        obstacle still gets a fresh local path.  If that splice fails, the frozen
        remainder is used as-is (NeuPAN still has the final say on avoidance).
        """
        route = self._frozen_route
        if not route:
            return None
        start = self.robot_state
        rx, ry = float(start[0, 0]), float(start[1, 0])
        index, distance = self._project_on_route(route, rx, ry)
        if distance > self.max_path_deviation:
            return None
        # drop the route point under/just behind the robot
        start_index = index if distance > 0.3 else index + 1
        if start_index >= len(route):
            return None
        points = list(route[start_index:])

        if self.freeze_window > 0 and self.local_grid is not None:
            anchor_index = None
            for j in range(start_index, len(route)):
                if math.hypot(route[j][0] - rx, route[j][1] - ry) >= self.freeze_window:
                    anchor_index = j
                    break
            if anchor_index is not None:
                anchor = route[anchor_index]
                fresh = self.local_grid.plan((rx, ry), anchor, self.local_inflation)
                if fresh:
                    fresh = self._smooth_path(fresh)
                    direct = math.hypot(anchor[0] - rx, anchor[1] - ry)
                    if _path_length(fresh) <= max(2.0 * direct + 2.0, direct + 4.0):
                        near = [(float(p[0]), float(p[1])) for p in fresh[:-1]]
                        if near:
                            points = near
                            for px, py in route[anchor_index:]:
                                if math.hypot(px - points[-1][0],
                                              py - points[-1][1]) >= 0.05:
                                    points.append((float(px), float(py)))
        return self._route_waypoints(points)

    def _frozen_route_ok(self, goal):
        """True while the frozen route still matches the goal and is unobstructed."""
        if self._frozen_route is None or self._frozen_goal is None:
            return False
        if math.hypot(float(goal[0, 0]) - self._frozen_goal[0],
                      float(goal[1, 0]) - self._frozen_goal[1]) > 0.05:
            return False
        if self.planner.initial_path is None:
            return False
        if self._path_deviation() > self.max_path_deviation:
            return False
        if self._reference_blocked():
            return False
        return True

    def _maybe_freeze_route(self, goal, source):
        """Freeze a route only after two consecutive similar A* plans.

        A single A* result may come from a partial cloud and pick a bad detour;
        requiring the next replan to agree (bearing/endpoint/length) makes the
        freeze conservative.  Any disagreement resets the confirmation streak.
        """
        if not self.freeze_route or self._last_full_route is None:
            return
        if len(self._last_full_route) < 3:
            return
        if source not in ('local A*', 'global shortest path (map)'):
            return
        if self._cloud_count < self.freeze_min_clouds:
            return
        route = [(float(x), float(y)) for x, y in self._last_full_route]
        goal_xy = (float(goal[0, 0]), float(goal[1, 0]))
        if self._pending_route is None or self._pending_goal != goal_xy:
            self._pending_route = route
            self._pending_goal = goal_xy
            self._stable_plans = 0
            return
        if self._route_similar(self._pending_route, route):
            self._stable_plans += 1
        else:
            self._stable_plans = 0
        self._pending_route = route
        if self._stable_plans < 1:
            return
        # two consecutive similar A* plans: safe to lock the route
        self._frozen_route = route
        self._frozen_goal = goal_xy
        self._stable_plans = 0
        self.get_logger().info(
            f'route frozen ({source}, {len(self._frozen_route)} points, confirmed)')

    def _unfreeze_route(self, reason):
        if self._frozen_route is not None:
            self.get_logger().info(f'route unfrozen ({reason})')
        self._frozen_route = None
        self._frozen_goal = None
        self._frozen_blocked_since = None
        self._pending_route = None
        self._pending_goal = None
        self._stable_plans = 0

    def _route_length(self, route):
        return sum(math.hypot(route[i + 1][0] - route[i][0],
                              route[i + 1][1] - route[i][1])
                   for i in range(len(route) - 1))

    def _route_similar(self, a, b):
        """True when two A* routes are close enough to call the plan stable."""
        if not a or not b:
            return False
        rx, ry = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])

        def bearing(route):
            for x, y in route:
                if math.hypot(x - rx, y - ry) >= 2.0:
                    return math.atan2(y - ry, x - rx)
            return None

        ba, bb = bearing(a), bearing(b)
        if ba is None or bb is None:
            return False
        if abs(math.atan2(math.sin(ba - bb), math.cos(ba - bb))) > math.radians(20.0):
            return False
        ea, eb = a[-1], b[-1]
        if math.hypot(ea[0] - eb[0], ea[1] - eb[1]) > 0.75:
            return False
        la, lb = self._route_length(a), self._route_length(b)
        return abs(la - lb) <= max(1.5, 0.25 * max(la, lb))

    def _update_reference_path(self, reason='', force=False):
        """(Re)build the reference path, keeping the previous one when it still works."""
        if self.goal is None or self.robot_state is None:
            return False
        if self._manual_path and not force:
            # keep the route the operator drew; only an explicit goal/recovery may
            # replace it
            return False
        now = time.time()
        if not force and (now - self._last_replan) < self.replan_interval:
            return False
        self._last_replan = now

        goal = self.goal
        if force:
            self._unfreeze_route(f'forced replan: {reason}')

        if self._frozen_route is not None:
            if self._frozen_route_ok(goal):
                waypoints = self._frozen_waypoints()
                if waypoints is not None:
                    self.planner.update_initial_path_from_waypoints(waypoints)
                    self.planner.reset()
                    self.arrived = False
                    if self.vis:
                        self._publish_path(self.global_path_pub, waypoints)
                    # The fresh near-end splice must actually clear the blockage.  If the
                    # frozen route is still blocked further ahead, drop the freeze and
                    # replan the whole route instead of nudging the window forever.
                    if reason:
                        # This update was triggered by a blocked path: give the fresh
                        # near-end splice a moment to clear it.  A short-lived/partial
                        # observation must not thaw the whole route, but a blockage that
                        # survives ~0.8 s means the frozen route is genuinely invalid.
                        self._blocked_check_at = 0.0
                        now_blocked = time.time()
                        if self._reference_blocked():
                            if self._frozen_blocked_since is None:
                                self._frozen_blocked_since = now_blocked
                            if now_blocked - self._frozen_blocked_since < 0.8:
                                return True
                            self._unfreeze_route('frozen window blocked persistently')
                        else:
                            self._frozen_blocked_since = None
                            self.get_logger().info(
                                f'frozen route window updated ({reason}): '
                                f'{len(waypoints)} waypoints',
                                throttle_duration_sec=2.0)
                            return True
                    else:
                        return True
            self._unfreeze_route(f'route invalid ({reason})')

        waypoints, source = self._build_waypoints(goal)
        if waypoints is None:
            if force and self.global_planner is None and not getattr(self, 'use_live_global_map', False):
                self.planner.update_initial_path_from_goal(self.robot_state, goal)
                self.get_logger().info(
                    f'no A* path ({reason}); using a straight reference path')
                return True
            self.get_logger().warn(
                f'no A* path found ({reason}); keeping the current reference path',
                throttle_duration_sec=2.0)
            return False

        # the full route is available now; freeze it even when the trimmed reference
        # below is judged equivalent and the actual update is skipped
        self._maybe_freeze_route(goal, source)

        if not force and self._same_direction(waypoints):
            # the replanned path leaves the same way: keep the current one to avoid the
            # reference churn that made the robot weave
            self.get_logger().info(
                f'replan ignored ({reason}): {source} path is equivalent',
                throttle_duration_sec=2.0)
            return False

        warm_controls = self.planner.cur_vel_array.copy()
        self.planner.update_initial_path_from_waypoints(waypoints)
        self.planner.reset()
        if self.planner.robot.omni_cartesian and reason == 'rolling window':
            self.planner.cur_vel_array = warm_controls
        self.arrived = False
        if self.vis:
            full = self._last_full_route
            full = [np.asarray([p[0], p[1], 0.0]).reshape(3, 1)
                    for p in full] if full else waypoints
            self._publish_path(self.global_path_pub, full)
        self.get_logger().info(
            f'reference path rebuilt ({reason}, {source}): {len(waypoints)} waypoints')
        return True

    def _reference_blocked(self):
        """True if an obstacle is now observed on the reference path ahead."""
        if self.local_grid is None or self.planner.initial_path is None:
            return False
        now = time.time()
        if now - getattr(self, '_blocked_check_at', 0.0) < 0.25:   # 4 Hz is plenty
            return False
        self._blocked_check_at = now
        path = self.planner.initial_path
        start_idx = getattr(self.planner.ipath, 'point_index', 0)
        # a slightly smaller inflation here: the path may legitimately hug an obstacle
        inflation = max(0.2, self.local_inflation * 0.75)
        # one vectorised query instead of one distance transform per path point
        sample = [pt for pt in path[start_idx:start_idx + 80]]
        if sample:
            xy = [(float(pt[0, 0]), float(pt[1, 0])) for pt in sample]
            free = self.local_grid.free_mask(xy, inflation)
            rx, ry = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
            for (x, y), is_free in zip(xy, free):
                if math.hypot(x - rx, y - ry) < 0.8 or math.hypot(x - rx, y - ry) > 5.0:
                    continue
                if not is_free:
                    return True
            return False
        for pt in path[start_idx:start_idx + 80]:
            distance = math.hypot(pt[0, 0] - self.robot_state[0, 0],
                                  pt[1, 0] - self.robot_state[1, 0])
            if distance > 5.0:
                break
            # the robot's own neighbourhood is NeuPAN's business; checking it here made
            # any path that starts next to a board look "blocked" and caused churn
            if distance < 0.8:
                continue
            if not self.local_grid.is_free((float(pt[0, 0]), float(pt[1, 0])), inflation):
                return True
        return False

    def _path_deviation(self):
        """Distance from the robot to the current reference path [m]."""
        path = self.planner.initial_path
        if path is None or self.robot_state is None:
            return 0.0
        x, y = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
        best = float('inf')
        for pt in path[::2]:
            d = math.hypot(float(pt[0, 0]) - x, float(pt[1, 0]) - y)
            if d < best:
                best = d
        return best

    # ------------------------------------------------------------------ #
    # Progress monitoring and recovery
    # ------------------------------------------------------------------ #
    def _is_oscillating(self, now):
        """True when the command keeps flipping direction without moving."""
        while self._cmd_history and (now - self._cmd_history[0][0]) > 1.5:
            self._cmd_history.popleft()
        hist = list(self._cmd_history)
        if len(hist) < 6:
            return False
        reversals = 0
        prev = None
        for _t, vx, vy in hist:
            norm = math.hypot(vx, vy)
            if norm < 0.2:
                prev = None
                continue
            cur = (vx / norm, vy / norm)
            if prev is not None and (cur[0] * prev[0] + cur[1] * prev[1]) < -0.3:
                reversals += 1
            prev = cur
        return reversals >= 4

    def _check_progress(self, now):
        """Detect a wedged/oscillating robot and trigger a recovery."""
        if (getattr(self,'simulation_travel_heading',False)
                and abs(getattr(self,'robot_yaw_rate',0.))>.2
                and getattr(self,'robot_speed',0.)<.3):
            self._stuck_since=self._stalled_since=None
            return
        # External routes belong to their selector/operator.  Exploration has
        # its own observed-free replanning and progress timeout; an unrequested
        # lateral escape here would leave that verified route.
        if self._manual_path:
            return
        if getattr(self, '_motion_block_reason', None) in ('local_obstacle_guard','map_obstacle_guard'):
            # A deliberate stop is not a stale reference or permission to reverse
            # open-loop. Replan with the same envelope, keeping the guard active.
            self._stuck_since = self._stalled_since = None
            if now-getattr(self,'_guard_replan_at',0.) > 1.:
                self._guard_replan_at = now
                self._update_reference_path(reason='safety guard blocked', force=True)
            return
        if len(self._pose_history) < 2:
            return
        while self._pose_history and (now - self._pose_history[0][0]) > self.stuck_time:
            self._pose_history.popleft()
        if len(self._pose_history) < 2 or (now - self._last_stuck_check) < 0.2:
            return
        self._last_stuck_check = now
        commanded = math.hypot(*self._last_action)
        oldest = self._pose_history[0]
        moved = math.hypot(self.robot_state[0, 0] - oldest[1],
                           self.robot_state[1, 0] - oldest[2])
        oscillating = self._is_oscillating(now)
        if commanded > 0.2 and moved < 0.3:
            self.get_logger().info(
                f'progress: commanded {commanded:.2f} m/s, moved {moved:.3f} m '
                f'in {self.stuck_time:.1f} s, oscillating={oscillating}',
                throttle_duration_sec=2.0)
        if commanded > 0.2 and (moved < self.stuck_distance or oscillating):
            if self._stuck_since is None:
                self._stuck_since = now
            elif (now - self._stuck_since) > self.stuck_time:
                self._stuck_since = None
                kind = 'wedged' if moved < 0.02 else ('oscillating' if oscillating else 'blocked')
                self.get_logger().warn(
                    f'no progress ({kind}): commanded {commanded:.2f} m/s, moved '
                    f'{moved:.3f} m, deviation {self._path_deviation():.2f} m')
                self._recover(kind)
        else:
            self._stuck_since = None

        # A second failure mode: the reference path ended/became stale and the
        # planner asks for (almost) no velocity while the goal is still far away.
        # That is not a collision stop; without this the robot can park forever.
        goal_distance = float('inf')
        if self.goal is not None and self.robot_state is not None:
            goal_distance = math.hypot(self.robot_state[0, 0] - self.goal[0, 0],
                                       self.robot_state[1, 0] - self.goal[1, 0])
        stalled = (self.goal is not None
                   and commanded < 0.25 and moved < self.stuck_distance
                   and self._escape is None and self._stop_since is None
                   and not self.arrived and not self.failed
                   and goal_distance > max(0.6, 2.0 * self.goal_tolerance))
        if stalled:
            if self._stalled_since is None:
                self._stalled_since = now
            elif (now - self._stalled_since) > 2.0:
                self._stalled_since = None
                self.get_logger().warn(
                    f'stalled at almost zero command ({commanded:.2f} m/s) with '
                    f'{goal_distance:.2f} m to the goal; re-anchoring')
                self._recover('stalled')
        else:
            self._stalled_since = None

    def _recover(self, kind):
        """Replan with clearance; back out of the slot when the robot is pinned."""
        self._recoveries += 1
        # a recovery is exactly the moment the frozen route is no longer trustworthy
        self._unfreeze_route(f'recovery/{kind}')
        if self._recoveries > self.max_recoveries:
            self.failed = True
            self._last_event = f'stuck ({kind}): giving up after {self.max_recoveries} tries'
            self.get_logger().warn(
                'cannot get around the obstacle; stopping (send a new goal to retry)',
                throttle_duration_sec=2.0)
            self._publish_stop()
            return

        deviation = self._path_deviation()
        try_reverse = kind == 'wedged' or (self._recoveries % 2 == 0)
        if try_reverse and self._start_reverse_escape():
            self._last_event = f'reversing out ({kind}, try {self._recoveries})'
            return
        if self._lateral_escape():
            self._last_event = f'lateral escape ({kind}, try {self._recoveries})'
            return
        if self._update_reference_path(reason=f'recover/{kind}', force=True):
            self._last_event = f'replanned around the obstacle ({kind})'
        elif deviation > self.max_path_deviation:
            self.planner.update_initial_path_from_goal(self.robot_state, self.goal)
            self.planner.reset()
            self._last_event = f'reference re-anchored ({kind})'
        else:
            self._last_event = f'no path around the obstacle ({kind})'

    def _lateral_escape(self):
        """Drive to the free direction with the most room (last-resort unstick).

        When the robot is pinned against a wall and both the replan and the reverse
        escape are refused, a short reference segment towards open space gets it out of
        the corner; the goal is replanned as soon as that segment is reached.
        """
        if self.local_grid is None or self.robot_state is None:
            return False
        x, y = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
        goal_bearing = None
        if self.goal is not None:
            goal_bearing = math.atan2(float(self.goal[1, 0]) - y, float(self.goal[0, 0]) - x)
        inflation = max(0.2, self.local_inflation * 0.6)
        best = None
        for i in range(24):
            angle = i * (2.0 * math.pi / 24.0)
            for dist in (2.0, 1.5, 1.1, 0.8):
                target = (x + dist * math.cos(angle), y + dist * math.sin(angle))
                if not self.local_grid.free_mask([target], inflation)[0]:
                    continue
                # prefer directions that are clear along the whole segment and roughly
                # towards the goal
                steps = max(3, int(dist / 0.25))
                samples = [(x + dist * t / steps * math.cos(angle),
                            y + dist * t / steps * math.sin(angle))
                           for t in range(1, steps + 1)]
                if not all(self.local_grid.free_mask(samples, inflation)):
                    continue
                score = dist
                if goal_bearing is not None:
                    diff = abs(math.atan2(math.sin(angle - goal_bearing),
                                          math.cos(angle - goal_bearing)))
                    score += 1.5 * math.cos(diff)
                if best is None or score > best[0]:
                    best = (score, target, angle)
                break
        if best is None:
            return False
        _score, target, angle = best
        waypoints = [
            np.array([[x], [y], [float(self.robot_state[2, 0])]]).reshape(3, 1),
            np.array([[target[0]], [target[1]], [angle]]).reshape(3, 1),
        ]
        self.planner.update_initial_path_from_waypoints(waypoints)
        self.planner.reset()
        self.arrived = False
        if self.vis:
            self._publish_path(self.global_path_pub, waypoints)
        self.get_logger().info(
            f'lateral escape: {math.hypot(target[0] - x, target[1] - y):.2f} m towards '
            f'{math.degrees(angle):+.0f} deg')
        return True

    def _start_reverse_escape(self):
        """Back out of a narrow slot for a moment (NeuPAN cannot un-wedge a robot)."""
        if self.goal is None or self.robot_state is None:
            return False
        yaw = float(self.robot_state[2, 0])
        x, y = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
        distance = min(1.2, 0.55 + 0.2 * self._recoveries)
        if self.local_grid is not None:
            behind = (x - 0.4 * math.cos(yaw), y - 0.4 * math.sin(yaw))
            if not self.local_grid.is_free(behind, max(0.2, self.local_inflation * 0.5)):
                return False       # nothing to back into
        duration = max(0.45, distance / max(self.reverse_speed, 0.1))
        self._escape = {'until': time.time() + duration, 'vx': -self.reverse_speed, 'vy': 0.0}
        self.planner.set_reference_speed(self.min_ref_speed)
        self._current_ref_speed = self.min_ref_speed
        self.get_logger().info(
            f'reverse escape: backing out {distance:.2f} m at {self.reverse_speed:.2f} m/s')
        return True

    def _adapt_corridor_clearance(self):
        if not getattr(self,'adaptive_route_clearance',False):return
        gp=self.global_planner
        budget=None
        path=self.planner.initial_path
        if gp is not None and path and not self._manual_path:
            index=self.planner.ipath.point_index
            interval=max(.02,self.planner.ipath.interval)
            horizon=max(1.,min(2.,self.base_ref_speed*.9+.4))
            xy=np.array([p[:2,0] for p in path[index:index+int(horizon/interval)+2]])
            if len(xy):
                cells=np.floor((xy-gp.origin)/gp.resolution).astype(int)
                inside=(cells[:,0]>=0)&(cells[:,0]<gp.width)&(cells[:,1]>=0)&(cells[:,1]<gp.height)
                if inside.all():
                    field=gp.distance
                    if getattr(self,'_avoid_route',None) and getattr(self,'_avoid_distance',None) is not None:
                        # A certified live detour includes the same padded
                        # observations as MPC. Ignoring them here restores the
                        # wide default comfort and pushes MPC off its own detour.
                        field=np.minimum(field,self._avoid_distance)
                    values=field[gp.height-1-cells[:,1],cells[:,0]]
                    narrow=int(np.argmin(values));clearance=float(values[narrow])
                    padding=gp.resolution/math.sqrt(2.)
                    if clearance>self.footprint_radius+padding:
                        budget=corridor_limits(clearance,self.footprint_radius,padding,
                            float(self.adjust_current['d_min']),float(self.adjust_current['d_max']),self.base_ref_speed)
                        budget['bilateral']=(len(xy)>1 and budget['available']<.10 and bilateral_obstacles(
                            field<gp.resolution/4,gp.origin,gp.resolution,xy[narrow],
                            xy[min(narrow+1,len(xy)-1)]-xy[max(0,narrow-1)]))
        effective=budget or dict(d_min=float(self.adjust_current['d_min']),
                                 d_max=float(self.adjust_current['d_max']),speed_cap=self.max_linear)
        previous=getattr(self,'_corridor_adjust',None)
        if previous is None or max(abs(effective[k]-previous[k]) for k in ('d_min','d_max'))>.015:
            self.planner.update_adjust_parameters(d_min=effective['d_min'],d_max=effective['d_max'])
        else:
            effective.update(d_min=previous['d_min'],d_max=previous['d_max'])
        self._corridor_adjust=effective
        self._corridor_speed_cap=effective['speed_cap']

    def _adapt_speed(self):
        """Slow the reference down when the robot gets close to an obstacle."""
        if not self.speed_adapt or self.base_ref_speed <= 0:
            return
        md = scalar(self.planner.min_distance)
        if not math.isfinite(md):
            target = self.base_ref_speed
        else:
            slowdown=self.slowdown_distance
            corridor=getattr(self,'_corridor_adjust',None)
            if corridor is not None:
                slowdown=min(slowdown,max(.12,1.25*corridor['d_max']))
            target=(self.base_ref_speed if md>=slowdown else
                    max(self.min_ref_speed,self.base_ref_speed*max(0.,md)/slowdown))
        target=min(target,getattr(self,'_corridor_speed_cap',target))
        if abs(target - self._current_ref_speed) > 0.05:
            self.planner.set_reference_speed(target)
            self._current_ref_speed = target

    # ------------------------------------------------------------------ #
    # Sensor processing
    # ------------------------------------------------------------------ #
    def _read_points(self, msg: PointCloud2):
        """Return the xyz points of a PointCloud2 as a (3, N) float array.

        ``sensor_msgs_py.point_cloud2.read_points`` builds one Python object per point
        (12k points at 10 Hz is ~50% of a core), so the cloud is decoded straight from
        the raw buffer with numpy instead.
        """
        pts = decode_xyz(msg)
        if pts is None or pts.shape[0] == 0:
            return None
        return pts.T.astype(np.float64)

    def receive_pointcloud(self, msg: PointCloud2):
        if self.pointcloud_processing_rate<=0.:
            self.pointcloud_callback(msg)
        else:
            # Bound raw history to 12 frames (0.24s at the real 50Hz rate).
            # A scan may arrive before its odometry in another DDS stream.
            with getattr(self,'_pointcloud_queue_lock',nullcontext()):
                self._pending_pointcloud.append(msg)

    def process_pending_pointcloud(self):
        self._consume_pending_odometry()
        pending=self._pending_pointcloud
        if self.robot_state is None:return
        # The independent receiver only appends messages. Drain atomically,
        # then release its lock before any geometry/filter/planner work.
        with getattr(self,'_pointcloud_queue_lock',nullcontext()):
            batch=list(pending)
            pending.clear()
        if not batch:return
        now=self.get_clock().now().nanoseconds*1e-9
        # Use the newest alignable scan, not a FIFO and not an always-future
        # latest scan which can starve processing while odometry catches up.
        valid=[]
        for msg in batch:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            age=now-stamp
            if -.1<=age<=.8:valid.append(msg)
        selected=None
        remaining=valid
        for index in range(len(valid)-1,-1,-1):
            msg=valid[index]
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if pose_at_time(self._scan_pose_history,stamp) is None:continue
            selected=msg;remaining=valid[index+1:]
            break
        with getattr(self,'_pointcloud_queue_lock',nullcontext()):
            retained=(remaining+list(pending))[-pending.maxlen:]
            pending.clear();pending.extend(retained)
        if selected is not None:self.pointcloud_callback(selected)

    def pointcloud_callback(self, msg: PointCloud2):
        if self.robot_state is None:
            return
        expected = str(self.get_parameter('expected_points_frame').value)
        if expected and msg.header.frame_id != expected:
            self.get_logger().warn(f'point cloud frame {msg.header.frame_id!r} != {expected!r}; '
                                   'refusing uncorrected sensor points', throttle_duration_sec=5.)
            return
        points = self._read_points(msg)
        if points is None:
            self.obstacle_points = None
            return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        scan_pose=pose_at_time(self._scan_pose_history,stamp)
        if scan_pose is None or self.get_clock().now().nanoseconds*1e-9-stamp>.8:
            return
        if bool(self.get_parameter('raw_mounted_points').value):
            pose3 = pose3d_at_time(self._scan_pose3d_history, stamp)
            if pose3 is None: return
            mount = mounting_transform(self.get_parameter('sensor_mount_xyz').value,
                                       self.get_parameter('sensor_mount_rpy').value)
            corrected, removed = process_scan(points.T,mount,rotation_matrix(pose3[1]),
                self.get_parameter('sensor_self_boxes').value,
                float(self.get_parameter('sensor_self_margin').value), self.lidar_height,
                yaw_swept=bool(self.get_parameter('sensor_self_yaw_swept').value))
            self._self_returns_removed = getattr(self,'_self_returns_removed',0)+removed
            points = corrected.T
            if not points.shape[1]:
                self.obstacle_points = None
                return
        self._cloud_count += 1
        self._cloud_stamp = stamp

        # 1. sensor height above the floor (auto-calibrated once, then smoothed)
        if self.lidar_height <= 0.0:
            floor_local = float(np.percentile(points[2, :], 0.5))
            est = -floor_local
            if 0.05 < est < 2.0:
                if self._lidar_height_est is None:
                    self._lidar_height_est = est
                else:
                    self._lidar_height_est = 0.95 * self._lidar_height_est + 0.05 * est
                self.lidar_height = self._lidar_height_est
            else:
                self.get_logger().warn(
                    f'cannot auto-detect the lidar height (candidate {est:.2f} m); '
                    'set the lidar_height parameter', throttle_duration_sec=5.0)
                return

        # 2. ground-referenced sensor frame -> ground-referenced map frame
        ranges = np.linalg.norm(points[0:2, :], axis=0)
        height = self.lidar_height + points[2, :]
        body_filtered = bool(self.get_parameter('points_body_filtered').value) or bool(self.get_parameter('raw_mounted_points').value)
        ground_estimate_valid = True
        if bool(self.get_parameter('fit_local_ground').value):
            terrain = getattr(self, 'terrain_ground', None)
            ground_points = np.column_stack([points[0], points[1], height])
            if terrain is not None:
                pose3 = pose3d_at_time(self._scan_pose3d_history, stamp)
                if pose3 is None:
                    return
                corrected, plane, ground_status = terrain.process(
                    ground_points, stamp, scan_pose, base_z=float(pose3[0][2]))
                ground_estimate_valid = ground_status['valid']
                self._ground_filter_status = ground_status
            else:
                corrected, plane = ground_relative(ground_points,
                    max_slope=float(self.get_parameter('ground_fit_max_slope').value))
            # decode_xyz has already removed nonfinite entries.
            height = corrected[:, 2]
            self._ground_plane = plane.tolist()

        x, y, yaw = (float(v) for v in scan_pose)
        c, s = math.cos(yaw), math.sin(yaw)
        px = c * points[0, :] - s * points[1, :] + x
        py = s * points[0, :] + c * points[1, :] + y

        # Display the processed scene including floor/overhead returns, independently
        # of the bounded collision input. Never feed this display cloud into control.
        scene_pub = getattr(self, 'scene_cloud_pub', None)
        now_scene = time.monotonic()
        if scene_pub is not None and now_scene - getattr(self, '_scene_cloud_at', 0.) >= .2:
            self._scene_cloud_at = now_scene
            visible = ranges <= self.max_range
            scene = np.column_stack([px[visible], py[visible], height[visible]])
            scene = scene[::max(1, int(math.ceil(len(scene) / 4000)))]
            display = PointCloud2()
            display.header.frame_id, display.header.stamp = self.map_frame, msg.header.stamp
            display.height, display.width = 1, len(scene)
            display.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                              for i, name in enumerate(('x', 'y', 'z'))]
            display.point_step, display.row_step = 12, len(scene)*12
            display.is_bigendian, display.is_dense = False, True
            display.data = scene.astype('<f4', copy=False).tobytes()
            scene_pub.publish(display)

        if self.mapping_observations_pub is not None and ground_estimate_valid:
            floor_tolerance = float(self.get_parameter('mapping_floor_tolerance').value)
            evidence = endpoint_evidence(
                np.column_stack([points[0],points[1],height]),
                ground_clearance=self.ground_clearance, max_height=self.box_height+.20,
                ground_tolerance=None if floor_tolerance < 0 else floor_tolerance,
                max_range=self.max_range,
                half_length=0. if body_filtered else self.box_length/2.+self.self_margin,
                half_width=0. if body_filtered else self.box_width/2.+self.self_margin)
            ex,ey = evidence[:,0].copy(),evidence[:,1].copy()
            evidence[:,0],evidence[:,1] = c*ex-s*ey+x,s*ex+c*ey+y
            observation = PointCloud2()
            observation.header.frame_id = self.map_frame
            observation.header.stamp = msg.header.stamp
            observation.height,observation.width = 1,len(evidence)
            observation.fields = [PointField(name=name,offset=i*4,
                datatype=PointField.FLOAT32,count=1) for i,name in enumerate(['x','y','z','evidence'])]
            observation.point_step,observation.row_step = 16,len(evidence)*16
            observation.is_bigendian,observation.is_dense = False,True
            observation.data = evidence.astype('<f4',copy=False).tobytes()
            self.mapping_observations_pub.publish(observation)

        keep = ((height >= self.ground_clearance) &
                (height <= self.box_height+.20) & (ranges <= self.max_range))

        # 3. drop the robot's own body: anything inside the footprint slightly inflated
        #    and below the box top can only be a self-hit
        half_l = self.box_length / 2.0 + self.self_margin
        half_w = self.box_width / 2.0 + self.self_margin
        in_box = self_hit_mask(np.column_stack([points[0],points[1],height]),
                               half_l,half_w,self.box_height+.15)
        if not body_filtered:
            keep &= ~in_box

        if not np.any(keep):
            self.obstacle_points = None
            self._side_obstacle_sample = None
            return

        cloud = np.vstack([px[keep], py[keep], height[keep]])
        if getattr(self, 'side_obstacle_max_lateral_speed', 0.) > 0.:
            self._side_obstacle_sample = (stamp, cloud[:2])
        # The live occupancy/stop guard sees ALL valid collision returns.
        # Bounded neural inputs must not erase a one-return pole by stride.
        self._update_local_grid(cloud)

        # 4. decimate with a fixed stride so the DUNE input stays bounded
        if cloud.shape[1] > self.max_points:
            stride = int(math.ceil(cloud.shape[1] / self.max_points))
            cloud = cloud[:, ::stride]

        self.obstacle_points = cloud

    def _update_local_grid(self, cloud):
        """Feed the rolling occupancy grid with the latest (ground-referenced) points."""
        if not self.use_local_grid or cloud is None:
            return
        center = (float(self.robot_state[0, 0]), float(self.robot_state[1, 0]))
        if self.local_grid is None:
            size = list(self.get_parameter('local_grid_size').value) or [40.0, 40.0]
            self.local_grid = LocalGrid(
                resolution=float(self.get_parameter('local_grid_resolution').value),
                size=tuple(size),
                center=center,
                decay=float(self.get_parameter('local_grid_decay').value),
                min_height=self.ground_clearance,
            )
            self.get_logger().info(
                f'local occupancy grid: {self.local_grid.width}x{self.local_grid.height} '
                f'cells at {self.local_grid.resolution} m around {center}')
        else:
            # re-center the rolling window when the robot approaches its border
            half_w = self.local_grid.width * self.local_grid.resolution / 2.0
            half_h = self.local_grid.height * self.local_grid.resolution / 2.0
            cx = self.local_grid.origin[0] + half_w
            cy = self.local_grid.origin[1] + half_h
            if (abs(center[0] - cx) > half_w * 0.6
                    or abs(center[1] - cy) > half_h * 0.6):
                self.local_grid = LocalGrid(
                    resolution=self.local_grid.resolution,
                    size=(2 * half_w, 2 * half_h),
                    center=center,
                    decay=self.local_grid.decay,
                    min_height=self.local_grid.min_height,
                    max_height=self.local_grid.max_height,
                )
        self.local_grid.update(cloud, stamp=time.time())

    # ------------------------------------------------------------------ #
    # Status (web UI / debugging)
    # ------------------------------------------------------------------ #
    def _mode(self):
        if self.robot_state is None:
            return 'no odometry'
        if self.failed:
            return 'failed'
        if self.arrived:
            return 'idle' if self.goal is None else 'arrived'
        if self.planner.initial_path is None:
            return 'waiting for goal'
        if (getattr(self, 'chassis_mode', 'velocity') == 'follow_gimbal'
                and self._follow_state() != 'ready'):
            return 'waiting for gimbal state'
        if getattr(self, '_motion_block_reason', None):
            return 'blocked'
        if self._escape:
            return 'reversing'
        return 'driving'

    def _status_dict(self):
        state = self.robot_state
        goal = self.goal
        dune = self.planner.dune_points
        nrmp = self.planner.nrmp_points
        return {
            'mode': self._mode(),
            'navigation_reference': str(self.get_parameter('navigation_reference').value),
            'motion_block_reason': getattr(self, '_motion_block_reason', None),
            'chassis_mode': getattr(self, 'chassis_mode', 'velocity'),
            'follow_state': self._follow_state(),
            'gimbal_relative_yaw': getattr(self, '_gimbal_yaw', None),
            'chassis_command_type': ('follow_gimbal' if getattr(self, '_last_chassis_type',
                                     ChassisCmd.VELOCITY) == ChassisCmd.FOLLOW_GIMBAL else 'velocity'),
            'event': self._last_event,
            'pose': None if state is None else [round(float(state[0, 0]), 3),
                                                round(float(state[1, 0]), 3),
                                                round(float(state[2, 0]), 3)],
            'cmd': [round(float(self._last_action[0]), 3),
                    round(float(self._last_action[1]), 3)],
            'raw_action': [round(float(v), 3) for v in self._raw_action],
            'tracking': (tracking_snapshot(state,self._last_action,self._scan_pose_history,
                self.planner.info.get('opt_state_list') if self.planner.info else None,
                self.get_clock().now().nanoseconds*1e-9) if self.omni else {}),
            'measured_speed': round(float(self.robot_speed), 3),
            'solve_ms': round(self._solve_ms, 2),
            'goal_plan_ms': round(getattr(self,'_goal_plan_ms',0.),2),
            'map_guard_count': self._map_guard_count,
            'local_guard_interventions': getattr(self,'_local_guard_count',0),
            'global_map': None if self.global_planner is None else self.global_planner.map_yaml_path,
            'goal': None if goal is None else [round(float(goal[0, 0]), 2),
                                               round(float(goal[1, 0]), 2),
                                               round(float(goal[2, 0]), 2)],
            'min_dist': round(scalar(self.planner.min_distance), 3),
            'points': 0 if self.obstacle_points is None else int(self.obstacle_points.shape[1]),
            'dune_points': 0 if dune is None else int(np.asarray(dune).shape[1]),
            'nrmp_points': 0 if nrmp is None else int(np.asarray(nrmp).shape[1]),
            'lidar_height': round(self.lidar_height, 3),
            'self_returns_removed': getattr(self, '_self_returns_removed', 0),
            'ground_plane': getattr(self, '_ground_plane', None),
            'ground_filter': getattr(self, '_ground_filter_status', None),
            'ground_clearance': self.ground_clearance,
            'raw_mounted_points': bool(self.get_parameter('raw_mounted_points').value),
            'sensor_self_yaw_swept': bool(self.get_parameter('sensor_self_yaw_swept').value),
            'sensor_self_rotation_covered': bool(self.get_parameter('sensor_self_rotation_covered').value),
            'sensor_mount_xyz': list(self.get_parameter('sensor_mount_xyz').value),
            'sensor_mount_rpy_degrees': [math.degrees(v) for v in self.get_parameter('sensor_mount_rpy').value],
            'box': [self.box_length, self.box_width, self.box_height],
            'footprint_radius': self.footprint_radius,
            'reference_clearance': getattr(self.global_planner,'last_route_clearance',None),
            'corridor':getattr(self,'_corridor_adjust',None),
            'pointcloud_source_age': (None if self._cloud_stamp is None else round(self.get_clock().now().nanoseconds*1e-9-self._cloud_stamp,3)),
            'pose_source_age': (None if not self._scan_pose_history else round(self.get_clock().now().nanoseconds*1e-9-self._scan_pose_history[-1][0],3)),
            'z_robot': self.z_robot,
            'max_linear': self.max_linear,
            'kinematics': 'omni' if self.omni else 'diff',
            'adjust': {k: round(float(v), 3) for k, v in self.adjust_current.items()},
            'adjust_defaults': {k: round(float(v), 3)
                                for k, v in self.adjust_defaults.items()},
            'ref_speed': round(float(self.base_ref_speed), 2),
            'ref_speed_default': round(float(self.ref_speed_default), 2),
            'live': {
                'max_linear': round(float(self.max_linear), 2),
                'max_angular': round(float(self.max_angular), 2),
                'collision_threshold': round(float(self.planner.collision_threshold), 3),
                'goal_tolerance': round(float(self.goal_tolerance), 2),
                'local_inflation': round(float(self.local_inflation), 2),
                'slowdown_distance': round(float(self.slowdown_distance), 2),
                'min_ref_speed': round(float(self.min_ref_speed), 2),
                'replan_interval': round(float(self.replan_interval), 2),
                'max_path_deviation': round(float(self.max_path_deviation), 2),
                'speed_adapt': bool(self.speed_adapt),
                'align_yaw': bool(self.align_yaw),
                'align_yaw_gain': round(float(self.align_yaw_gain), 2),
                'guidance_mode': bool(self.guidance_mode),
                'guide_lookahead': round(float(self.guide_lookahead), 2),
                'guide_window': round(float(self.guide_window), 2),
                'vfh_range': round(float(self.vfh_range), 2),
                'vfh_clearance': round(float(self.vfh_clearance), 2),
                'vfh_w_goal': round(float(self.vfh_w_goal), 2),
                'vfh_w_clear': round(float(self.vfh_w_clear), 2),
                'vfh_w_smooth': round(float(self.vfh_w_smooth), 2),
            },
            'guide': None if self._guide is None else [round(float(self._guide[0]), 3),
                                                       round(float(self._guide[1]), 3),
                                                       round(float(self._guide[2]), 3)],
            'live_defaults': {k: (bool(v) if isinstance(v, bool) else round(float(v), 3))
                              for k, v in getattr(self, 'live_defaults', {}).items()},
        }

    def publish_status(self):
        self._consume_pending_odometry()
        msg = String()
        msg.data = json.dumps(self._status_dict(), ensure_ascii=False)
        self.status_pub.publish(msg)
        # Mapping and the web view must keep observing while the robot is idle,
        # arrived or paused between exploration goals.
        if self.vis and self._due('_cloud_at', self.cloud_rate):
            self._publish_obstacles()

    # ------------------------------------------------------------------ #
    # Control loop
    # ------------------------------------------------------------------ #
    def control_loop(self):
        try:
            self._control_loop()
        except Exception as exc:  # keep driving/planning even if one cycle fails
            self._control_errors = getattr(self, '_control_errors', 0) + 1
            self.get_logger().error(
                f'control loop error #{self._control_errors}: {exc!r}',
                throttle_duration_sec=2.0)
            self._publish_stop(force_velocity=True, reason='control_loop_error')

    def _stop_at_goal(self):
        if self.goal is None:return False
        distance=float(np.linalg.norm(self.goal[:2]-self.robot_state[:2]))
        if distance>self.goal_tolerance:return False
        # A goal inside the tolerance is a braking command, never another
        # approach/recovery request while the chassis is still settling.
        if getattr(self,'robot_speed',0.)>.18:
            self._publish_stop(force_velocity=True,reason='settling_at_goal')
        else:
            self.arrived=True
            self._last_event=f'arrived (distance {distance:.2f} m)'
            self.get_logger().info(f'>>> {self._last_event}')
            self._publish_stop()
        return True

    def _control_loop(self):
        self._consume_pending_odometry()
        if getattr(self,'_pending_pointcloud',None):
            now=self.get_clock().now().nanoseconds*1e-9
            if self._cloud_stamp is None or now-self._cloud_stamp>.25:
                self.process_pending_pointcloud()
        if self.robot_state is None:
            self.get_logger().info('waiting for odometry...', throttle_duration_sec=2.0)
            self._publish_stop(force_velocity=True)
            return

        if (self.planner.initial_path is None and self.use_startup_waypoints
                and len(self.planner.waypoints) > 0):
            # generate the reference path from the current pose through the yaml waypoints
            self.planner.set_initial_path_from_state(self.robot_state)
            self.arrived = False
            # adopt the path end as the goal so the arrival / final-approach logic works
            # the same way as with an explicit goal
            if self.goal is None and self.planner.initial_path is not None:
                last = self.planner.initial_path[-1]
                self.goal = np.array([[float(last[0, 0])], [float(last[1, 0])],
                                      [float(last[2, 0])]]).reshape(3, 1)
                self._last_event = (f'start-up goal ({self.goal[0, 0]:.2f}, '
                                    f'{self.goal[1, 0]:.2f}) from planner.yaml')

        # The startup goal must be applied BEFORE the "no reference path" early
        # return, otherwise a --goal run waits forever when use_startup_waypoints
        # is disabled (the goal would never be converted into a path).
        if self.startup_goal is not None and self.goal is None:
            self.set_goal(self.startup_goal)

        if self.planner.initial_path is None:
            self.get_logger().info('waiting for a reference path (click 2D Goal Pose)...',
                                   throttle_duration_sec=5.0)
            self._broadcast_robot_tf()
            if self._due('_cloud_at', self.cloud_rate):
                self._publish_obstacles()
            if self._due('_viz_at', self.viz_rate):
                self._publish_visualization(None)
            self._publish_goal()
            self._publish_stop()
            return

        self._broadcast_robot_tf()
        self._publish_goal()

        if (getattr(self, 'chassis_mode', 'velocity') == 'follow_gimbal'
                and self._follow_state() != 'ready'):
            self._publish_stop(force_velocity=True)
            return

        if self._escape:
            if time.time() < self._escape['until']:
                # open-loop back-out: NeuPAN cannot help while the robot is wedged
                yaw = float(self.robot_state[2, 0])
                speed = float(self._escape['vx'])       # negative = backwards
                self._publish_action(np.array([[speed * math.cos(yaw)],
                                               [speed * math.sin(yaw)]]))
                self._broadcast_robot_tf()
                return
            self._escape = None
            self._update_reference_path(reason='after reverse', force=True)
            self._publish_stop()
            return

        if self.arrived or self.failed:
            self._publish_stop()
            if self._due('_viz_at', self.viz_rate):
                self._publish_visualization(self.planner.info)
            return

        if self._stop_at_goal():return

        # Refresh the rolling reference before its end enters the MPC horizon;
        # otherwise every window boundary asks the optimiser to brake to zero.
        if not self._manual_path and self.goal is not None:
            self._maybe_dynamic_detour()
            path = self.planner.initial_path
            idx = self.planner.ipath.point_index
            remaining = (len(path) - idx - 1) * self.planner.ipath.interval
            endpoint_gap = float(np.linalg.norm(path[-1][:2] - self.goal[:2]))
            if remaining < 3.0 and endpoint_gap > .10:
                self._update_reference_path(reason='rolling window')
            elif self._path_deviation() > self.max_path_deviation:
                self._map_route = None
                self._avoid_route = None
                self._update_reference_path(reason='path deviation', force=True)

        stamp = self.get_clock().now().nanoseconds * 1e-9
        if self._cloud_stamp is None or stamp - self._cloud_stamp > 0.8:
            self._publish_stop(force_velocity=True, reason='pointcloud_stale')
            return
        self._adapt_corridor_clearance()
        self._adapt_speed()
        solve_start = time.perf_counter()
        points = self.obstacle_points
        if self.global_planner is not None:
            points = self.global_planner.expand_unknown_points(
                points, padding=float(self.get_parameter('unknown_obstacle_padding').value),
                max_height=self.z_robot + self.box_height / 2.0 + .20,
                z_robot=self.z_robot)
            known = self.global_planner.nearby_surface(self.robot_state[:2, 0], height=self.z_robot)
            if known.shape[1]:
                points = known if points is None else np.hstack([points, known])
        action, info = self.planner(self.robot_state, points)
        self._solve_ms = (time.perf_counter() - solve_start) * 1000.0
        self._raw_action = action[:, 0].tolist()
        self._consume_pending_odometry()
        if self._stop_at_goal():return

        # Final-approach speed cap: the planner may still be at full speed when its
        # reference path ends 0.2 m from the goal.  Stopping instantly then lets the
        # chassis coast out of the tolerance circle, so damp the last 1.5 m instead.
        if self.goal is not None:
            dx = float(self.goal[0, 0]) - float(self.robot_state[0, 0])
            dy = float(self.goal[1, 0]) - float(self.robot_state[1, 0])
            distance = math.hypot(dx, dy)
            braking=max(.3,min(1.2,self.max_linear_accel*.75))
            latency=.25+self.cmd_filter_tau
            approach_range=max(1.5,self.max_linear**2/(2*braking)+self.max_linear*latency+self.goal_tolerance)
            if distance < approach_range:
                cap=approach_speed_limit(distance,self.max_linear,braking,latency,
                    settle_radius=max(.05,self.goal_tolerance-.05))
                speed = math.hypot(float(action[0, 0]),
                                   float(action[1, 0]) if action.shape[0] > 1 else 0.0)
                if speed > cap:
                    action = action * (cap / speed)

        if self._due('_cloud_at', self.cloud_rate):
            self._publish_obstacles()

        now_ts = time.time()
        self._adapt_speed()
        self._check_progress(now_ts)
        if (not self._manual_path and self.global_planner is None
                and self.use_local_planner and self._stuck_since is None
                and self._reference_blocked()):
            self._update_reference_path(reason='path blocked')

        if info['arrive']:
            distance_to_goal = float('inf')
            if self.goal is not None:
                distance_to_goal = math.hypot(self.robot_state[0, 0] - self.goal[0, 0],
                                              self.robot_state[1, 0] - self.goal[1, 0])
            if self.goal is None or distance_to_goal <= self.goal_tolerance:
                if self.goal is not None and getattr(self,'robot_speed',0.)>.18:
                    self._publish_action(np.zeros((2,1)))
                    return
                self.arrived = True
                where = ('end of the reference path' if self.goal is None
                         else f'distance {distance_to_goal:.2f} m')
                self._last_event = f'arrived ({where})'
                self.get_logger().info(f'>>> arrived ({where})', throttle_duration_sec=1.0)
                self._publish_stop()
            else:
                if self._manual_path:
                    self.failed = True
                    self._last_event = 'external route ended before reaching the goal'
                    self._publish_stop()
                    return
                # end of the current reference segment (local carrot): keep going
                self.get_logger().info(
                    f'reference segment finished, {distance_to_goal:.2f} m to the goal',
                    throttle_duration_sec=1.0)
                self._update_reference_path(reason='segment finished')
                if distance_to_goal < 1.5:
                    self._final_approach()      # do not publish the zero action
                # else: the window just ended far from the goal; do NOT use the
                # (<=0.55 m/s) final-approach helper here.  It made the car brake
                # and re-steer every guide_window metres, which looked like
                # stuttering/weaving on a straight run.  The next control cycle
                # follows the freshly built reference at full speed.
        elif info['stop']:
            self.get_logger().warn(
                f'stop: min_dist={scalar(self.planner.min_distance):.3f} < '
                f'threshold={self.planner.collision_threshold:.3f}',
                throttle_duration_sec=1.0)
            self._publish_stop(force_velocity=True)
            # a safety stop next to an obstacle is not a dead end: bend the reference
            # path away and let NeuPAN back out of the corner
            if self._stop_since is None:
                self._stop_since = time.time()
            elif (time.time() - self._stop_since) > 0.5:
                self._stop_since = None
                if self.goal is not None and not self._manual_path:
                    # pinned next to an obstacle: back out / go to the free direction
                    self._recover('safety stop')
        else:
            self._stop_since = None
            self._publish_action(action)

        self._publish_visualization(info)

        now = self.get_clock().now()
        if (now - self._last_log).nanoseconds > 2e9:
            self._last_log = now
            self.get_logger().info(
                f'pose=({self.robot_state[0, 0]:.2f}, {self.robot_state[1, 0]:.2f}, '
                f'{self.robot_state[2, 0]:.2f}) '
                f'min_dist={scalar(self.planner.min_distance):.3f} '
                f'points={0 if self.obstacle_points is None else self.obstacle_points.shape[1]} '
                f'lidar_h={self.lidar_height:.2f} '
                f'v=({self._last_action[0]:.2f}, {self._last_action[1]:.2f})')

    def _final_approach(self, max_speed=None):
        """Drive the last metre to the goal when the reference path is exhausted.

        NeuPAN returns a zero action once it reaches the end of the reference path; if
        the goal is still further away (the guide window ended, or the goal sits just
        beyond the path tolerance) publishing that zero would freeze the robot.
        """
        if self.goal is None or self.robot_state is None:
            return
        dx = float(self.goal[0, 0]) - float(self.robot_state[0, 0])
        dy = float(self.goal[1, 0]) - float(self.robot_state[1, 0])
        distance = math.hypot(dx, dy)
        if distance < 1e-3:
            self._publish_stop()
            return
        # gentle, damped approach: a fast final leg overshoots the goal and the robot
        # then has to turn around
        speed = min(max_speed or self.max_linear, 0.55, .9*distance,
                    approach_speed_limit(distance,self.max_linear,
                        max(.3,min(1.2,self.max_linear_accel*.75)),.25+self.cmd_filter_tau,
                        settle_radius=max(.05,self.goal_tolerance-.05)))
        self._publish_action(np.array([[speed * dx / distance], [speed * dy / distance]]))

    def gimbal_state_callback(self, msg: Gimbal):
        """Relative joint yaw, never an assumed world heading or a zero fallback."""
        yaw = float(msg.yaw)
        if not math.isfinite(yaw):
            self._gimbal_yaw = self._gimbal_received_at = None
            self.get_logger().warn('invalid gimbal yaw; follow translation is stopped',
                                   throttle_duration_sec=2.)
            return
        self._gimbal_yaw = math.remainder(yaw, 2. * math.pi)
        self._gimbal_received_at = self.get_clock().now().nanoseconds * 1e-9

    def _follow_state(self):
        if getattr(self, 'chassis_mode', 'velocity') != 'follow_gimbal':
            return 'velocity'
        if getattr(self, '_follow_suspended', False):
            return 'suspended_by_cancel'
        if getattr(self, '_gimbal_yaw', None) is None or getattr(self, '_gimbal_received_at', None) is None:
            return 'waiting_for_gimbal_state'
        age = self.get_clock().now().nanoseconds * 1e-9 - self._gimbal_received_at
        if age < -.01 or age > self.gimbal_state_timeout:
            return 'gimbal_state_stale'
        return 'ready'

    def _smooth_command(self, values, max_accels, frame_yaw=None):
        """First-order filter + per-axis acceleration limit for the chassis command.

        NeuPAN's action can change by several m/s between two 40 Hz cycles (reference
        switches, MPC re-alignment).  Sending that raw to the chassis feels jerky; this
        filter is the difference between "teleporting velocity" and a smooth ramp.
        """
        # The stored planar command belonged to the previous chassis frame.
        # Re-express it before filtering so turning beneath a world-fixed
        # velocity does not invent sideways acceleration or a direction lag.
        previous_yaw = getattr(self, '_filtered_cmd_yaw', None)
        if frame_yaw is not None and previous_yaw is not None:
            delta_yaw = previous_yaw - frame_yaw
            c, s = math.cos(delta_yaw), math.sin(delta_yaw)
            x, y = self._filtered_cmd[:2]
            self._filtered_cmd[:2] = [c*x-s*y, s*x+c*y]
        self._filtered_cmd_yaw = frame_yaw
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_cmd_time <= 0.0:
            dt = 0.02
        else:
            dt = min(0.1, max(1e-3, now - self._last_cmd_time))
        raw = np.asarray(values, dtype=float)
        tau = max(0.0, self.cmd_filter_tau)
        alpha = 1.0 if tau <= 0.0 else dt / (tau + dt)
        target = self._filtered_cmd + alpha * (raw - self._filtered_cmd)
        delta = target - self._filtered_cmd
        for i, limit in enumerate(max_accels):
            cap = max(0.0, limit) * dt
            if cap > 0.0 and abs(delta[i]) > cap:
                delta[i] = math.copysign(cap, delta[i])
        self._filtered_cmd = self._filtered_cmd + delta
        self._last_cmd_time = now
        return (float(self._filtered_cmd[0]), float(self._filtered_cmd[1]),
                float(self._filtered_cmd[2]))

    def _live_velocity_guard(self):
        """Snapshot only recent observed hits; keep the unknown window open.

        The cached guard is not assigned to global_planner and cannot alter
        route selection. LocalGrid rows increase with world y; its timestamps
        use wall seconds while cache expiry uses a monotonic clock.
        """
        grid = getattr(self,'local_grid',None)
        if grid is None or GlobalPlanner is None:
            return None,.20
        period = float(self.get_parameter('local_guard_update_interval').value)
        if not math.isfinite(period):
            period = .20
        period = min(.25,max(.05,period))
        now = time.monotonic()
        previous = getattr(self,'_local_velocity_guard_at',None)
        if (getattr(self,'_local_velocity_guard',None) is None
                or getattr(self,'_local_velocity_guard_grid',None) is not grid
                or previous is None or not 0. <= now-previous < period):
            observed = grid.occupied(stamp=time.time()).reshape(grid.height,grid.width)
            self._local_velocity_guard = GlobalPlanner.from_obstacle_mask(
                observed,grid.resolution,grid.origin)
            self._local_velocity_guard_grid = grid
            self._local_velocity_guard_at = now
        return self._local_velocity_guard,period

    def _limit_side_obstacle_velocity(self, world_velocity):
        limit = getattr(self, 'side_obstacle_max_lateral_speed', 0.)
        sample = getattr(self, '_side_obstacle_sample', None)
        if limit <= 0. or sample is None or np.linalg.norm(world_velocity) <= limit:
            return world_velocity
        stamp, points = sample
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        path = self.planner.initial_path
        if not -.1 <= age <= .25 or path is None or len(path) < 2:
            return world_velocity
        index = min(self.planner.ipath.point_index, len(path) - 1)
        local_path = np.asarray([p[:2, 0] for p in path[max(0, index - 2):index + 4]])
        return limit_nearby_side_velocity(world_velocity, self.robot_state[:2, 0], local_path,
                                          points, self.footprint_radius + .5, limit)

    def _publish_action(self, action: np.ndarray):
        """Publish the planner action.

        NeuPAN's omni model integrates ``state += dt * [v cos(phi), v sin(phi), 0]`` in the
        *world* frame, i.e. the action is a world-frame velocity, while ChassisCmd wants a
        chassis-frame velocity.  Rotating it by -yaw is therefore required (it used to be
        a no-op only because the robot always drove with yaw ~ 0).
        """
        self._motion_block_reason = None
        follow = getattr(self, 'chassis_mode', 'velocity') == 'follow_gimbal'
        if follow and self._follow_state() != 'ready':
            self._publish_stop(force_velocity=True)
            return
        self._cmd_history.append((time.time(), float(action[0, 0]),
                                  float(action[1, 0]) if action.shape[0] > 1 else 0.0))
        cmd = ChassisCmd()
        cmd.type = ChassisCmd.VELOCITY
        if self.omni:
            yaw = float(self.robot_state[2, 0]) if self.robot_state is not None else 0.0
            c, s = math.cos(yaw), math.sin(yaw)
            world = np.array([float(action[0, 0]), float(action[1, 0])])
            body = np.array([c * world[0] + s * world[1],
                             -s * world[0] + c * world[1]])
            cap=min(self.max_linear,getattr(self,'_corridor_speed_cap',self.max_linear))
            body *= min(1.0, cap / max(1e-8, np.linalg.norm(body)))
            vx, vy = float(body[0]), float(body[1])
            speed = math.hypot(vx, vy)
            wz = 0.0
            if self.align_yaw and not follow and speed > 0.15:
                # car-like: turn the chassis towards the planner's travel direction and
                # drive forward only.  Pure lateral (vy) commands make the mecanum
                # wheels fight each other, so the car visibly rocks on a straight line.
                target_yaw = math.atan2(body[1], body[0])   # body frame
                err = math.atan2(math.sin(target_yaw), math.cos(target_yaw))
                wz = float(np.clip(self.align_yaw_gain * err, -1.0, 1.0))
                vx = speed * max(0.0, math.cos(err))
                vy = 0.0
            else:
                # no car-like steering: suppress tiny lateral corrections
                if abs(vy) < self.lateral_deadband and abs(vx) > 0.3:
                    vy = 0.0
            vx, vy, wz = self._smooth_command(
                (vx, vy, wz),
                (self.max_linear_accel, self.max_linear_accel, self.max_angular_accel), frame_yaw=yaw)
            world_cmd = np.array([c * vx - s * vy, s * vx + c * vy])
            guard,source,margin,delay = None,None,0.,.15
            if self.global_planner is not None:
                if bool(self.get_parameter('map_guard_enabled').value):
                    guard,source = self.global_planner,'map'
                    margin = max(0.,float(self.get_parameter('map_guard_margin').value))
            elif (getattr(self,'local_grid',None) is not None
                    and bool(self.get_parameter('local_guard_enabled').value)):
                guard,period = self._live_velocity_guard()
                source = 'local'
                margin = float(self.get_parameter('local_guard_margin').value)
                margin = max(0.,margin) if math.isfinite(margin) else .30
                # The live mask may predate a newly seen hit by one cache
                # interval; include that latency in the same braking contract.
                delay += period
            if guard is not None:
                safe = guard.constrain_velocity(
                    self.robot_state[:2, 0], world_cmd, self.robot_velocity_world,
                    footprint_radius=getattr(self, 'footprint_radius',
                        math.hypot(self.box_length, self.box_width)/2.)+margin,reaction_time=delay,
                    braking_acceleration=max(.1,min(1.5,self.max_linear_accel)))
                if getattr(self,'guard_preserve_direction',False):
                    safe=preserve_direction(world_cmd,safe)
                if np.linalg.norm(world_cmd) > 1e-3 and np.linalg.norm(safe) < 1e-3:
                    self._motion_block_reason = source + '_obstacle_guard'
                if np.linalg.norm(safe - world_cmd) > 1e-3:
                    if source == 'map':
                        self._map_guard_count += 1
                    else:
                        self._local_guard_count = getattr(self,'_local_guard_count',0)+1
                world_cmd = safe
            if self.robot_state is not None:
                world_cmd = self._limit_side_obstacle_velocity(world_cmd)
            vx, vy = c * world_cmd[0] + s * world_cmd[1], -s * world_cmd[0] + c * world_cmd[1]
            # The next filter cycle starts from what was actually published.
            self._filtered_cmd[:2] = [vx, vy]
            cmd.twist.linear.x = vx
            cmd.twist.linear.y = vy
            cmd.twist.angular.z = wz
            self._last_action = (vx, vy)
            if follow:
                # FOLLOW_GIMBAL's linear fields are in the yaw-joint frame.
                # The lower-level controller converts them back exactly once.
                gc, gs = math.cos(self._gimbal_yaw), math.sin(self._gimbal_yaw)
                cmd.type = ChassisCmd.FOLLOW_GIMBAL
                cmd.twist.linear.x = gc*vx + gs*vy
                cmd.twist.linear.y = -gs*vx + gc*vy
                cmd.twist.angular.z = 0.  # heading belongs to the gimbal follower
        else:
            vx = float(np.clip(action[0, 0], -self.max_linear, self.max_linear))
            wz = float(np.clip(action[1, 0], -self.max_angular, self.max_angular))
            vx, _, wz = self._smooth_command(
                (vx, 0.0, wz),
                (self.max_linear_accel, self.max_linear_accel, self.max_angular_accel))
            cmd.twist.linear.x = vx
            cmd.twist.angular.z = wz
            self._last_action = (vx, wz)
        self._last_chassis_type = cmd.type
        self.cmd_pub.publish(cmd)

    def _publish_stop(self, force_velocity=False, reason=None):
        self._motion_block_reason = reason
        cmd = ChassisCmd()
        # Normal zero translation preserves the user's heading ownership.
        # Cancel, failed planning and safety stops override yaw as well.
        keep_follow = (not force_velocity and not getattr(self, 'failed', False)
                       and self._follow_state() == 'ready')
        cmd.type = ChassisCmd.FOLLOW_GIMBAL if keep_follow else ChassisCmd.VELOCITY
        self._last_action = (0.0, 0.0)
        self._filtered_cmd = np.zeros(3)
        self._filtered_cmd_yaw = None
        self._last_cmd_time = 0.0
        self._last_chassis_type = cmd.type
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------------ #
    # Visualization helpers
    # ------------------------------------------------------------------ #
    def _due(self, attr, rate):
        """True (and update the stamp) when ``rate`` Hz throttle allows a publish."""
        now = time.time()
        if now - getattr(self, attr) >= 1.0 / rate:
            setattr(self, attr, now)
            return True
        return False

    def _publish_global_map(self):
        """Publish the loaded PGM for RViz; this does not change planner state."""
        if not self.vis or self.global_planner is None:
            return
        planner = self.global_planner
        probability = planner.pixel.astype(np.float64) / 255.0
        if not planner.negate:
            probability = 1.0 - probability
        cells = np.full(planner.pixel.shape, -1, dtype=np.int8)
        cells[probability <= planner.free_thresh] = 0
        cells[probability >= planner.occupied_thresh] = 100

        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(planner.resolution)
        msg.info.width = int(planner.width)
        msg.info.height = int(planner.height)
        msg.info.origin.position.x = float(planner.origin[0])
        msg.info.origin.position.y = float(planner.origin[1])
        msg.info.origin.orientation.w = 1.0
        # PGM row zero is north; OccupancyGrid row zero is the south edge.
        # A typed int8 array bypasses per-cell Python validation. Converting
        # 480k cells through a list used to block the control callback group.
        msg.data = array('b',cells[::-1].tobytes())
        self.global_map_pub.publish(msg)

    def _publish_visualization(self, info):
        """Publish everything RViz needs; also runs while parked (arrived/failed)."""
        if not self.vis:
            return
        if info:
            self._publish_path(self.plan_pub, info.get('opt_state_list'))
            self._publish_path(self.ref_state_pub, info.get('ref_state_list'))
        self._publish_initial_path()
        self._publish_markers(self.dune_marker_pub, self.planner.dune_points,
                              (0.63, 0.13, 0.94), 0.05)
        self._publish_markers(self.nrmp_marker_pub, self.planner.nrmp_points,
                              (1.0, 0.5, 0.0), 0.03)
        self._publish_robot_marker()

    def _publish_path(self, pub, state_list):
        if not state_list:
            return
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for state in state_list:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(state[0, 0])
            ps.pose.position.y = float(state[1, 0])
            ps.pose.orientation = yaw_to_quat(float(state[2, 0]) if state.shape[0] > 2 else 0.0)
            path.poses.append(ps)
        pub.publish(path)

    def _publish_initial_path(self):
        if self.planner.initial_path is None:
            return
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for pt in self.planner.initial_path:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(pt[0, 0])
            ps.pose.position.y = float(pt[1, 0])
            ps.pose.orientation = yaw_to_quat(float(pt[2, 0]) if len(pt) > 2 else 0.0)
            path.poses.append(ps)
        self.initial_path_pub.publish(path)

    def _publish_guide(self):
        """Publish the current guidance point (the soft direction hint)."""
        if self._guide is None:
            return
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(self._guide[0])
        ps.pose.position.y = float(self._guide[1])
        ps.pose.orientation = yaw_to_quat(float(self._guide[2]))
        self.guide_pub.publish(ps)

    def _publish_goal(self):
        if not self.vis or self.goal is None:
            return
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(self.goal[0, 0])
        ps.pose.position.y = float(self.goal[1, 0])
        ps.pose.orientation = yaw_to_quat(float(self.goal[2, 0]))
        self.goal_pub.publish(ps)

    def _publish_obstacles(self):
        if not self.vis or self.obstacle_points is None:
            return
        pts = self.obstacle_points.T
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = pts.shape[0]
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * pts.shape[0]
        msg.is_dense = True
        msg.data = np.ascontiguousarray(pts.astype(np.float32)).tobytes()
        self.cloud_pub.publish(msg)

    def _publish_markers(self, pub, points, rgb, size):
        if points is None:
            return
        ma = MarkerArray()
        for idx, pt in enumerate(points.T):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = idx
            m.type = Marker.SPHERE
            m.scale.x = m.scale.y = m.scale.z = size
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.0
            m.pose.position.x = float(pt[0])
            m.pose.position.y = float(pt[1])
            m.pose.position.z = float(pt[2]) if len(pt) > 2 else 0.3
            m.pose.orientation.w = 1.0
            ma.markers.append(m)
        pub.publish(ma)

    def _publish_robot_marker(self):
        if self.robot_state is None:
            return
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.id = 0
        m.type = Marker.CUBE
        m.scale.x = self.box_length
        m.scale.y = self.box_width
        m.scale.z = self.box_height
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.4, 0.45
        if getattr(self, 'robot_marker_follow_tf', False):
            # Keep fixed geometry in the measured body frame. RViz re-transforms
            # frame_locked markers from live TF even while MPC/visualization is
            # busy. A map-frame copy would freeze the last processed odometry
            # and incorrectly label that old pose with the current wall time.
            m.header.frame_id = self.base_frame
            m.header.stamp.sec = m.header.stamp.nanosec = 0  # latest TF
            m.frame_locked = True
            m.pose.position.z = self.z_robot-float(self.get_parameter('chassis_clearance').value)
            m.pose.orientation.w = 1.0
            self.robot_marker_pub.publish(m)
            return
        m.pose.position.x = float(self.robot_state[0, 0])
        m.pose.position.y = float(self.robot_state[1, 0])
        if hasattr(self,'robot_position3d'):
            q = self.robot_quaternion
            offset = self.z_robot-float(self.get_parameter('chassis_clearance').value)
            center = self.robot_position3d+rotation_matrix(q)@np.array([0.,0.,offset])
            m.pose.position.x,m.pose.position.y,m.pose.position.z = map(float,center)
            m.pose.orientation = Quaternion(x=float(q[0]),y=float(q[1]),z=float(q[2]),w=float(q[3]))
        else:
            m.pose.position.z = self.z_robot
            m.pose.orientation = yaw_to_quat(float(self.robot_state[2, 0]))
        self.robot_marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = NeuPANBridge()
    executor=MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
