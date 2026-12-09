#!/usr/bin/env python3
"""Web bridge: stream the NeuPAN/RViz view to a browser and accept goals from it.

This is the "RViz in the browser" part of the fzsd2026 NeuPAN demo.  It runs a small
ROS 2 node that aggregates the planner topics into one JSON frame and serves it over
HTTP (Server-Sent Events) together with a single-page canvas UI:

    http://127.0.0.1:8088/

Topics it reads (published by ``neupan_ros2_bridge.py``)
    /neupan_status            std_msgs/String      JSON: mode, pose, goal, min_dist, ...
    /neupan_obstacles         sensor_msgs/PointCloud2   filtered obstacle points (map)
    /neupan_plan              nav_msgs/Path        optimised trajectory
    /neupan_ref_state         nav_msgs/Path        reference states
    /neupan_initial_path      nav_msgs/Path        initial/reference path
    /neupan_global_path       nav_msgs/Path        A* path (when enabled)
    /dune_point_markers       visualization_msgs/MarkerArray
    /nrmp_point_markers       visualization_msgs/MarkerArray
    /neupan_map               nav_msgs/OccupancyGrid  live SLAM map (web/map_builder.py)
    /neupan_guide             geometry_msgs/PoseStamped  guidance point (soft direction)

Topics it writes
    /goal_pose                geometry_msgs/PoseStamped   (click on the map)
    /neupan_cancel            std_msgs/Empty              ("stop" button)
    /neupan_set_params        std_msgs/String             (live planner tuning, JSON)
    /neupan_save_map          std_msgs/String             (save the SLAM map, "保存地图")
    /neupan_set_map           std_msgs/String             (load a saved map as global map)

Run it standalone::

    python3 web/web_server.py --port 8088
    # or together with everything else: ./run_sim.sh --web
"""

import argparse
import json
import math
import os
import re
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from flask import Flask, Response, jsonify, request, send_from_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PIL import Image
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, String
from visualization_msgs.msg import MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, 'static')
MAP_DIR = os.path.realpath(os.path.join(os.path.dirname(HERE), 'map'))
MAP_SAVE_TIMEOUT = 3.0
MAP_SAVE_LOCK = threading.Lock()
MAP_SAVING = set()


def map_path(path):
    """Resolve YAML paths only within this application's controlled map directory."""
    if not isinstance(path, str) or not path:
        raise ValueError('请选择地图列表中的地图。')
    resolved = os.path.realpath(path if os.path.isabs(path) else os.path.join(MAP_DIR, path))
    if (os.path.commonpath([MAP_DIR, resolved]) != MAP_DIR
            or os.path.splitext(resolved)[1].lower() not in ('.yaml', '.yml')):
        raise ValueError('请选择地图列表中的地图。')
    return resolved


def map_metadata(path):
    path = map_path(path)
    with open(path, 'r') as stream:
        cfg = yaml.safe_load(stream)
    image_path = os.path.realpath(os.path.join(os.path.dirname(path), cfg['image']))
    if (os.path.commonpath([MAP_DIR, image_path]) != MAP_DIR
            or os.path.splitext(image_path)[1].lower() != '.pgm'):
        raise ValueError('地图必须使用地图目录中的 PGM 文件。')
    resolution = float(cfg['resolution'])
    origin = [float(value) for value in cfg['origin']]
    if resolution <= 0.0 or not math.isfinite(resolution) or len(origin) < 3 or not all(map(math.isfinite, origin)):
        raise ValueError('地图尺寸或原点无效。')
    with Image.open(image_path) as image:
        width, height = image.size
        image.verify()
    if width <= 0 or height <= 0:
        raise ValueError('地图尺寸无效。')
    return {'path': path, 'name': os.path.splitext(os.path.basename(path))[0],
            'width': width, 'height': height, 'resolution': resolution,
            'origin': origin, 'modified_at': os.path.getmtime(path)}

# Live-tunable NeuPAN parameters: name, label, range and what it does. Served to the
# UI so the sliders and the topic share one definition.
PARAM_SPECS = [
    # ---- core (always visible) -------------------------------------------
    {'name': 'q_s', 'label': 'q_s 路径跟踪权重', 'min': 0.1, 'max': 20.0, 'step': 0.1,
     'group': 'core', 'hint': '越大越贴着参考路径走（太小会绕圈，太大会卡在障碍前）'},
    {'name': 'p_u', 'label': 'p_u 速度代价', 'min': 0.1, 'max': 5.0, 'step': 0.1,
     'group': 'core', 'hint': '越大越倾向于减速'},
    {'name': 'eta', 'label': 'eta 避障权重', 'min': 1.0, 'max': 40.0, 'step': 0.5,
     'group': 'core', 'hint': '越大越保守，离障碍越远'},
    {'name': 'd_max', 'label': 'd_max 避障作用距离 [m]', 'min': 0.15, 'max': 1.5,
     'step': 0.05, 'group': 'core', 'hint': '障碍进入这个距离就开始干预'},
    {'name': 'd_min', 'label': 'd_min 允许最小距离 [m]', 'min': 0.01, 'max': 0.5,
     'step': 0.01, 'group': 'core', 'hint': '碰撞约束的软下界'},
    {'name': 'ref_speed', 'label': 'ref_speed 参考速度 [m/s]', 'min': 0.3, 'max': 3.0,
     'step': 0.1, 'group': 'core', 'hint': '参考路径速度（靠近障碍时自动降速叠加）'},
    # ---- advanced --------------------------------------------------------
    {'name': 'max_linear', 'label': 'max_linear 速度上限 [m/s]', 'min': 0.2, 'max': 3.0,
     'step': 0.1, 'group': 'advanced', 'hint': '实际下发速度的钳位'},
    {'name': 'max_angular', 'label': 'max_angular 角速度上限 [rad/s]', 'min': 0.2,
     'max': 6.28, 'step': 0.1, 'group': 'advanced', 'hint': '仅差速底盘用'},
    {'name': 'collision_threshold', 'label': 'collision_threshold 停车阈值 [m]',
     'min': 0.0, 'max': 0.5, 'step': 0.01, 'group': 'advanced',
     'hint': '最小间距小于它就触发安全停车'},
    {'name': 'goal_tolerance', 'label': 'goal_tolerance 到点半径 [m]', 'min': 0.1,
     'max': 1.0, 'step': 0.05, 'group': 'advanced', 'hint': '判定“到达”的距离'},
    {'name': 'local_inflation', 'label': 'local_inflation 参考路径净空 [m]', 'min': 0.2,
     'max': 1.0, 'step': 0.05, 'group': 'advanced',
     'hint': 'A* 膨胀半径：比这窄的缝不会进参考路径（立刻生效，只影响新规划）'},
    {'name': 'slowdown_distance', 'label': 'slowdown_distance 降速距离 [m]', 'min': 0.2,
     'max': 3.0, 'step': 0.1, 'group': 'advanced', 'hint': '离障碍多近开始降参考速度'},
    {'name': 'min_ref_speed', 'label': 'min_ref_speed 最低参考速度 [m/s]', 'min': 0.2,
     'max': 2.0, 'step': 0.1, 'group': 'advanced', 'hint': '降速的下限'},
    {'name': 'replan_interval', 'label': 'replan_interval 重规划间隔 [s]', 'min': 0.2,
     'max': 3.0, 'step': 0.1, 'group': 'advanced', 'hint': '两次重规划的最小间隔'},
    {'name': 'max_path_deviation', 'label': 'max_path_deviation 重锚定偏差 [m]',
     'min': 0.3, 'max': 5.0, 'step': 0.1, 'group': 'advanced',
     'hint': '偏离参考路径超过它就重新锚定'},
    {'name': 'speed_adapt', 'label': 'speed_adapt 靠近障碍自动降速', 'type': 'bool',
     'group': 'advanced', 'hint': '关掉则固定用 ref_speed'},
    {'name': 'guidance_mode', 'label': 'guidance_mode 只做方向引导', 'type': 'bool',
     'group': 'advanced', 'hint': '开=全局只给方向指引（短参考段）；关=直接按 A* 整条路线走'},
    {'name': 'guide_lookahead', 'label': 'guide_lookahead 引导点距离 [m]', 'min': 1.0,
     'max': 6.0, 'step': 0.25, 'group': 'advanced',
     'hint': '引导点在车前方多远（越大越“大方向”，越小越贴车）'},
    {'name': 'guide_window', 'label': 'guide_window 引导窗口 [m]', 'min': 2.0, 'max': 20.0,
     'step': 0.5, 'group': 'advanced',
     'hint': '参考路径只保留前方这么多米（越大越“锁路线”，越小越自由）'},
    {'name': 'align_yaw', 'label': 'align_yaw 车头朝向行进方向', 'type': 'bool',
     'group': 'advanced', 'hint': '关掉则只平移不转向（麦轮侧滑）'},
    {'name': 'align_yaw_gain', 'label': 'align_yaw_gain 转向增益', 'min': 0.2, 'max': 5.0,
     'step': 0.1, 'group': 'advanced', 'hint': '车头对准行进方向的快慢'},
]


# --------------------------------------------------------------------------- #
# Shared state
# --------------------------------------------------------------------------- #
class Store:
    """Latest planner snapshot, shared between the ROS node and the HTTP handlers."""

    def __init__(self):
        self.lock = threading.Lock()
        self.version = 0
        self.data = {
            'seq': 0,
            'frame': 'map',
            'status': {'mode': 'starting'},
            'cloud': [],
            'dune': [],
            'nrmp': [],
            'plan': [],
            'ref': [],
            'initial': [],
            'astar': [],
            'blue': {},
            'blue_goals': {},
            'exploration': None,
        }

    def update(self, **kwargs):
        with self.lock:
            self.data.update(kwargs)
            self.version += 1
            self.data['seq'] = self.version
            self.data['stamp'] = time.time()

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.data))


STORE = Store()


# --------------------------------------------------------------------------- #
# ROS node
# --------------------------------------------------------------------------- #
class WebBridge(Node):
    def __init__(self, cloud_max=300, point_rate=12.0):
        super().__init__('neupan_web')
        self.cloud_max = cloud_max
        self._last_cloud_time = 0.0
        self._min_cloud_period = 1.0 / max(1.0, point_rate)

        cloud_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                               history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(String, '/neupan_status', self.on_status, 10)
        self.create_subscription(PointCloud2, '/neupan_obstacles', self.on_cloud, cloud_qos)
        self.create_subscription(PointCloud2, '/neupan_scene_cloud', self.on_scene, cloud_qos)
        self.create_subscription(String, '/robot/sensors/status', self.on_sensor_status, 10)
        self.create_subscription(String, '/simulation/frame_diagnostics', self.on_frame_diagnostics, 10)
        for topic, key in (('/neupan_plan', 'plan'),
                           ('/neupan_ref_state', 'ref'),
                           ('/neupan_initial_path', 'initial'),
                           ('/neupan_global_path', 'astar')):
            self.create_subscription(Path, topic,
                                     lambda msg, k=key: self.on_path(k, msg), 10)
        for topic, key in (('/dune_point_markers', 'dune'),
                           ('/nrmp_point_markers', 'nrmp')):
            self.create_subscription(MarkerArray, topic,
                                     lambda msg, k=key: self.on_markers(k, msg), 10)

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.path_pub = self.create_publisher(Path, '/initial_path', 10)
        self.cancel_pub = self.create_publisher(Empty, '/neupan_cancel', 10)
        self.exploration_pub = self.create_publisher(String, '/neupan_explore_control', 10)
        self.exploration_status = None
        self.exploration_received_at = None
        self.create_subscription(String, '/neupan_exploration_status',
                                 self.on_exploration_status, 10)
        self.map_pub = None  # set below (kept for clarity)
        self.save_map_pub = self.create_publisher(String, '/neupan_save_map', 10)
        self.set_map_pub = self.create_publisher(String, '/neupan_set_map', 10)
        self.map_msg = None
        self.map_version = 0
        self._status_map_path = None
        self._status_map_errors = set()
        self.create_subscription(OccupancyGrid, '/neupan_map', self.on_map, 2)
        self.create_subscription(PoseStamped, '/neupan_guide', self.on_guide, 10)

        # Blue sentries: positions/exploration goals from the auto_explorer nodes.
        self.blue = {}
        self.blue_goals = {}
        for ns in ('blue_standard_robot1', 'blue_standard_robot2'):
            self.create_subscription(
                Odometry, f'/{ns}/chassis_odometry_gt',
                lambda msg, n=ns: self.on_blue_odom(msg, n), 10)
            self.create_subscription(
                PoseStamped, f'/{ns}/explore_goal',
                lambda msg, n=ns: self.on_blue_goal(msg, n), 10)
            self.create_subscription(
                PoseStamped, f'/{ns}/goal_pose',
                lambda msg, n=ns: self.on_blue_goal(msg, n), 10)
        self.params_pub = self.create_publisher(String, '/neupan_set_params', 10)
        self.get_logger().info('web bridge ready')

    # ---- callbacks -------------------------------------------------------- #
    def on_status(self, msg: String):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(status, dict):
            return
        distance = status.get('min_dist')
        if isinstance(distance, (int, float)) and not math.isfinite(distance):
            # Python accepts Infinity/NaN when decoding ROS JSON, but browsers
            # reject them in the SSE frame's JSON.parse.
            status['min_dist'] = None
        map_path = status.get('global_map')
        if (isinstance(map_path, str) and map_path
                and (map_path != self._status_map_path or self.map_msg is None)
                and map_path not in self._status_map_errors):
            self._load_status_map(map_path)
        self._status_map_path = map_path
        update = {'status': status}
        if status.get('points', 1) == 0:
            # the bridge has no obstacle points right now; do not keep an old cloud
            update['cloud'] = []
        STORE.update(**update)

    def on_exploration_status(self, msg: String):
        try:
            status = json.loads(msg.data, parse_constant=lambda _value: None)
        except (TypeError, ValueError):
            return
        if (not isinstance(status, dict) or status.get('mode')
                not in ('idle', 'exploring', 'paused', 'complete', 'failed')):
            return
        self.exploration_status = status
        self.exploration_received_at = time.monotonic()
        STORE.update(exploration=dict(status, received_at=time.time()))

    def on_blue_odom(self, msg: Odometry, ns: str):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.z * q.z + q.y * q.y))
        self.blue[ns] = [round(p.position.x, 3), round(p.position.y, 3),
                         round(yaw, 3)]
        STORE.update(blue=dict(self.blue))

    def on_blue_goal(self, msg: PoseStamped, ns: str):
        self.blue_goals[ns] = [round(msg.pose.position.x, 3),
                               round(msg.pose.position.y, 3)]
        STORE.update(blue_goals=dict(self.blue_goals))

    def on_frame_diagnostics(self, msg: String):
        try:
            value=json.loads(msg.data)
        except (ValueError,TypeError):
            return
        if isinstance(value,dict):
            STORE.update(frame_diagnostics=value, frame_diagnostics_received_at=time.time())

    def on_sensor_status(self, msg: String):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(value, dict):
            STORE.update(sensors=value, sensors_received_at=time.time())

    def on_scene(self, msg: PointCloud2):
        # The bridge has already used the scan timestamp to transform to map.
        # Refuse any other frame instead of drawing sensor coordinates as world.
        if msg.header.frame_id != STORE.snapshot().get('frame', 'map'):
            return
        arr = decode_xyz(msg)
        pts = [] if arr is None else arr[::max(1, math.ceil(len(arr)/4000))].round(3).tolist()
        STORE.update(scene=pts, scene_received_at=time.time(), scene_frame=msg.header.frame_id)

    def on_cloud(self, msg: PointCloud2):
        now = time.time()
        if now - self._last_cloud_time < self._min_cloud_period:
            return
        self._last_cloud_time = now
        arr = decode_xyz(msg)
        if arr is None or len(arr) == 0:
            # never leave a stale cloud on the canvas when the bridge has no obstacles
            STORE.update(cloud=[])
            return
        pts = arr.tolist()
        if not pts:
            STORE.update(cloud=[])
            return
        if len(pts) > self.cloud_max:
            step = int(math.ceil(len(pts) / self.cloud_max))
            pts = pts[::step]
        STORE.update(cloud=[[round(p[0], 2), round(p[1], 2), round(p[2], 2)] for p in pts])

    def on_path(self, key, msg: Path):
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]
        STORE.update(**{key: pts})

    def on_markers(self, key, msg: MarkerArray):
        pts = [[round(m.pose.position.x, 3), round(m.pose.position.y, 3),
                round(m.pose.position.z, 3)] for m in msg.markers]
        STORE.update(**{key: pts})

    # ---- commands --------------------------------------------------------- #
    def send_initial_pose(self, x, y, yaw):
        # Clear any previous navigation request before changing map alignment.
        self.exploration_control('manual')
        self.cancel_pub.publish(Empty())
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = math.radians(15.0) ** 2
        self.initial_pose_pub.publish(msg)

    def send_goal(self, x, y, yaw=0.0):
        self.exploration_control('manual')
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self.goal_pub.publish(msg)
        self.get_logger().info(f'web goal: ({x:.2f}, {y:.2f})')

    def send_path(self, points):
        """Publish a hand-drawn route on /initial_path (manual reference)."""
        self.exploration_control('manual')
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        n = len(points)
        for i, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            if i + 1 < n:
                yaw = math.atan2(points[i + 1][1] - y, points[i + 1][0] - x)
            elif i > 0:
                yaw = math.atan2(y - points[i - 1][1], x - points[i - 1][0])
            else:
                yaw = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        self.get_logger().info(f'manual path: {n} points')

    def cancel(self):
        self.exploration_control('manual')
        self.cancel_pub.publish(Empty())
        self.get_logger().info('web cancel')

    def exploration_control(self, action):
        msg = String()
        msg.data = action
        self.exploration_pub.publish(msg)
        self.get_logger().info(f'web exploration: {action}')

    def exploration_ready(self):
        return (self.exploration_received_at is not None
                and time.monotonic() - self.exploration_received_at < 6.0)

    def on_guide(self, msg: PoseStamped):
        import math as _m
        q = msg.pose.orientation
        yaw = _m.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.z * q.z + q.y * q.y))
        STORE.update(guide=[round(msg.pose.position.x, 3),
                            round(msg.pose.position.y, 3), round(yaw, 3)])

    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg
        self.map_version += 1
        STORE.update(map_version=self.map_version)

    def _load_status_map(self, path):
        """Display the PGM already accepted by the planner, once per map change.

        This is only called from ROS planner status, never directly from an HTTP
        payload.  Subsequent SLAM /neupan_map messages remain free to replace it.
        """
        try:
            if not os.path.isabs(path):
                raise ValueError('planner global_map must be an absolute YAML path')
            with open(path, 'r') as stream:
                cfg = yaml.safe_load(stream)
            resolution = float(cfg['resolution'])
            origin = [float(v) for v in cfg['origin']]
            occupied_thresh = float(cfg.get('occupied_thresh', 0.65))
            free_thresh = float(cfg.get('free_thresh', 0.196))
            if (resolution <= 0.0 or not math.isfinite(resolution)
                    or len(origin) < 3 or not all(math.isfinite(v) for v in origin)
                    or not 0.0 <= free_thresh < occupied_thresh <= 1.0):
                raise ValueError('invalid map resolution, origin or occupancy thresholds')
            image_path = os.path.join(os.path.dirname(path), cfg['image'])
            with Image.open(image_path) as image:
                pixels = np.asarray(image.convert('L'), dtype=np.float64) / 255.0
            occupancy = pixels if int(cfg.get('negate', 0)) else 1.0 - pixels
            grid = np.full(pixels.shape, -1, dtype=np.int8)
            grid[occupancy < free_thresh] = 0
            grid[occupancy >= occupied_thresh] = 100
            msg = OccupancyGrid()
            msg.header.frame_id = 'map'
            msg.info.resolution = resolution
            msg.info.height, msg.info.width = grid.shape
            msg.info.origin.position.x, msg.info.origin.position.y = origin[:2]
            msg.info.origin.orientation.z = math.sin(origin[2] / 2.0)
            msg.info.origin.orientation.w = math.cos(origin[2] / 2.0)
            # PGM row zero is north; OccupancyGrid starts at the south-west cell.
            msg.data = grid[::-1, :].reshape(-1).tolist()
            self.on_map(msg)
            self.get_logger().info(f'web: showing planner map {path}')
        except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
            self._status_map_errors.add(path)
            self.get_logger().warn(f'web: cannot show planner map {path}: {exc}')

    def save_map(self, prefix: str):
        msg = String()
        msg.data = prefix
        self.save_map_pub.publish(msg)
        self.get_logger().info(f'web: save map -> {prefix}')

    def save_map_available(self):
        return self.save_map_pub.get_subscription_count() > 0

    def load_map(self, path: str):
        msg = String()
        msg.data = path
        self.set_map_pub.publish(msg)
        self.get_logger().info(f'web: load global map {path}')

    def map_snapshot(self, downsample=2):
        """Downsampled map with run-length encoding (small enough for the browser)."""
        if self.map_msg is None:
            return None
        info = self.map_msg.info
        w, h = info.width, info.height
        arr = np.array(self.map_msg.data, dtype=np.int8).reshape(h, w)
        step = downsample if w >= 300 else 1
        arr = arr[::step, ::step]
        flat = arr.reshape(-1)
        runs = []
        prev = int(flat[0])
        count = 1
        for value in flat[1:]:
            v = int(value)
            if v == prev:
                count += 1
            else:
                runs.append([prev, count])
                prev, count = v, 1
        runs.append([prev, count])
        return {
            'version': self.map_version,
            'resolution': info.resolution * step,
            'width': arr.shape[1],
            'height': arr.shape[0],
            'origin': [info.origin.position.x, info.origin.position.y],
            'runs': runs,
        }

    def set_params(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload)
        self.params_pub.publish(msg)
        self.get_logger().info(f'web params: {payload}')


NODE = None


def ros_thread(args):
    global NODE
    rclpy.init()
    NODE = WebBridge(cloud_max=args.cloud_max, point_rate=args.point_rate)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(NODE)
    try:
        executor.spin()
    except (KeyboardInterrupt, Exception):  # pragma: no cover
        pass
    finally:
        executor.shutdown()
        NODE.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# --------------------------------------------------------------------------- #
# HTTP app
# --------------------------------------------------------------------------- #
app = Flask(__name__, static_folder=None)


@app.route('/')
@app.route('/nav')
@app.route('/mapping')
def index():
    return send_from_directory(STATIC, 'index.html')


@app.route('/<path:name>')
def static_files(name):
    return send_from_directory(STATIC, name)


@app.route('/api/state')
def api_state():
    return jsonify(STORE.snapshot())


@app.route('/api/stream')
def api_stream():
    def generate():
        last = -1
        while True:
            data = STORE.snapshot()
            if data['seq'] != last:
                last = data['seq']
                yield 'data: ' + json.dumps(data, separators=(',', ':')) + '\n\n'
            time.sleep(0.04)

    return Response(generate(), mimetype='text/event-stream',
                    headers={'Cache-Control': 'no-cache',
                             'X-Accel-Buffering': 'no',
                             'Connection': 'keep-alive'})


@app.route('/api/initialpose', methods=['POST'])
def api_initial_pose():
    payload = request.get_json(silent=True)
    try:
        if not isinstance(payload, dict):
            raise ValueError()
        x, y, yaw = (float(payload[key]) for key in ('x', 'y', 'yaw'))
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError()
    except (KeyError, TypeError, ValueError, OverflowError):
        return jsonify({'ok': False, 'error': '初始位置需要有限的 x、y 和 yaw。'}), 400
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    NODE.send_initial_pose(x, y, yaw)
    return jsonify({'ok': True, 'initial_pose': [x, y, yaw]})


@app.route('/api/goal', methods=['POST'])
def api_goal():
    payload = request.get_json(silent=True) or {}
    try:
        x = float(payload['x'])
        y = float(payload['y'])
    except (KeyError, TypeError, ValueError):
        return jsonify({'ok': False, 'error': 'x and y are required'}), 400
    yaw = float(payload.get('yaw', 0.0))
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    NODE.send_goal(x, y, yaw)
    return jsonify({'ok': True, 'goal': [x, y, yaw]})


@app.route('/api/path', methods=['POST'])
def api_path():
    payload = request.get_json(silent=True) or {}
    pts = payload.get('points')
    if not isinstance(pts, list) or len(pts) < 2:
        return jsonify({'ok': False, 'error': 'at least two points are required'}), 400
    try:
        points = [(float(p[0]), float(p[1])) for p in pts]
    except (TypeError, ValueError, IndexError):
        return jsonify({'ok': False, 'error': 'points must be [[x, y], ...]'}), 400
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    NODE.send_path(points)
    return jsonify({'ok': True, 'points': len(points)})


@app.route('/api/stop', methods=['POST'])
def api_stop():
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    NODE.cancel()
    return jsonify({'ok': True})


@app.route('/api/exploration', methods=['POST'])
def api_exploration():
    payload = request.get_json(silent=True) or {}
    if not isinstance(payload, dict) or payload.get('action') not in ('start', 'pause', 'stop'):
        return jsonify({'ok': False, 'error': 'action must be start, pause or stop'}), 400
    if NODE is None or not NODE.exploration_ready():
        return jsonify({'ok': False, 'error': '自主探索节点未连接，请先启动建图环境。'}), 503
    NODE.exploration_control(payload['action'])
    return jsonify({'ok': True, 'action': payload['action']})


@app.route('/api/map', methods=['GET'])
def api_map():
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    snap = NODE.map_snapshot()
    if snap is None:
        return jsonify({'ok': False, 'error': 'no map yet'}), 404
    snap['ok'] = True
    return jsonify(snap)


@app.route('/api/map/save', methods=['POST'])
def api_map_save():
    if NODE is None or not NODE.save_map_available():
        return jsonify({'ok': False, 'error': '建图节点未连接，请先启动建图环境。'}), 503
    payload = request.get_json(silent=True) or {}
    name = payload.get('name') if isinstance(payload, dict) else None
    if not isinstance(name, str) or not re.fullmatch(r'[\w\-\u4e00-\u9fff]{1,80}', name):
        return jsonify({'ok': False, 'error': '请输入新的地图名称，只使用汉字、字母、数字、短横线或下划线。'}), 400
    directory = os.path.realpath(os.path.join(MAP_DIR, 'generated'))
    if os.path.commonpath([MAP_DIR, directory]) != MAP_DIR:
        return jsonify({'ok': False, 'error': '地图保存目录不可用。'}), 503
    prefix = os.path.join(directory, name)
    paths = [prefix + '.pgm', prefix + '.yaml']
    with MAP_SAVE_LOCK:
        if prefix in MAP_SAVING or any(os.path.lexists(path) for path in paths):
            return jsonify({'ok': False, 'error': '该地图名称已存在，请换一个新名称。'}), 409
        MAP_SAVING.add(prefix)
    try:
        os.makedirs(directory, exist_ok=True)
        NODE.save_map(prefix)
        deadline = time.monotonic() + MAP_SAVE_TIMEOUT
        # This HTTP worker waits for the mapper's actual file output.  ROS callbacks
        # continue in their executor thread; sending the request alone is not success.
        while time.monotonic() < deadline:
            try:
                if all(os.path.isfile(path) and os.path.getsize(path) > 0 for path in paths):
                    metadata = map_metadata(paths[1])
                    return jsonify({'ok': True, 'saved': True, 'prefix': prefix,
                                    'path': paths[1], 'map': metadata})
            except (OSError, ValueError, TypeError, KeyError, SyntaxError, yaml.YAMLError):
                pass  # the mapper may still be finishing one of the two files
            time.sleep(0.05)
        return jsonify({'ok': False, 'error': '地图尚未保存，请确认建图节点正在运行后重试。'}), 504
    except OSError:
        return jsonify({'ok': False, 'error': '地图保存目录不可写。'}), 503
    finally:
        with MAP_SAVE_LOCK:
            MAP_SAVING.discard(prefix)


@app.route('/api/maps', methods=['GET'])
def api_maps():
    maps = []
    for directory in (MAP_DIR, os.path.join(MAP_DIR, 'generated')):
        if not os.path.isdir(directory):
            continue
        for name in os.listdir(directory):
            if os.path.splitext(name)[1].lower() not in ('.yaml', '.yml'):
                continue
            try:
                maps.append(map_metadata(os.path.join(directory, name)))
            except (OSError, ValueError, TypeError, KeyError, SyntaxError, yaml.YAMLError):
                continue
    maps.sort(key=lambda item: item['modified_at'], reverse=True)
    return jsonify({'ok': True, 'maps': maps,
                    'current': STORE.snapshot().get('status', {}).get('global_map')})


@app.route('/api/map/load', methods=['POST'])
def api_map_load():
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    payload = request.get_json(silent=True) or {}
    try:
        metadata = map_metadata(payload.get('path') if isinstance(payload, dict) else None)
    except (OSError, ValueError, TypeError, KeyError, SyntaxError, yaml.YAMLError):
        return jsonify({'ok': False, 'error': '请选择地图列表中有效的 PGM 地图。'}), 400
    path = metadata['path']
    NODE.load_map(path)
    return jsonify({'ok': True, 'queued': True, 'path': path,
                    'message': '地图加载请求已发送。'})


@app.route('/api/params', methods=['GET'])
def api_params_get():
    status = STORE.snapshot().get('status', {})
    current = dict(status.get('adjust', {}))
    current.update(status.get('live', {}))
    defaults = dict(status.get('adjust_defaults', {}))
    defaults.update(status.get('live_defaults', {}))
    current['ref_speed'] = status.get('ref_speed')
    defaults['ref_speed'] = status.get('ref_speed_default')
    return jsonify({
        'specs': PARAM_SPECS,
        'current': current,
        'defaults': defaults,
        'ref_speed': status.get('ref_speed'),
        'ref_speed_default': status.get('ref_speed_default'),
    })


@app.route('/api/params', methods=['POST'])
def api_params_set():
    if NODE is None:
        return jsonify({'ok': False, 'error': 'ROS node not ready'}), 503
    payload = request.get_json(silent=True) or {}
    if payload.get('reset'):
        NODE.set_params({'reset': True})
        return jsonify({'ok': True, 'reset': True})
    values = {}
    for spec in PARAM_SPECS:
        name = spec['name']
        if name not in payload:
            continue
        if spec.get('type') == 'bool':
            values[name] = bool(payload[name])
            continue
        try:
            value = float(payload[name])
        except (TypeError, ValueError):
            continue
        values[name] = min(spec['max'], max(spec['min'], value))
    if not values:
        return jsonify({'ok': False, 'error': 'no valid parameter in the request'}), 400
    NODE.set_params(values)
    return jsonify({'ok': True, 'applied': values})


@app.route('/api/health')
def api_health():
    data = STORE.snapshot()
    return jsonify({'ok': True, 'mode': data['status'].get('mode'),
                    'seq': data['seq'], 'ros': NODE is not None})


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


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8088)
    parser.add_argument('--cloud-max', type=int, default=600,
                        help='max obstacle points sent to the browser')
    parser.add_argument('--point-rate', type=float, default=10.0,
                        help='max obstacle cloud update rate [Hz]')
    args = parser.parse_args(remove_ros_args()[1:])

    thread = threading.Thread(target=ros_thread, args=(args,), daemon=True)
    thread.start()
    time.sleep(1.0)

    print(f'[web] NeuPAN web view on http://{args.host}:{args.port}/')
    app.run(host=args.host, port=args.port, threaded=True, debug=False, use_reloader=False)


if __name__ == '__main__':
    main()
