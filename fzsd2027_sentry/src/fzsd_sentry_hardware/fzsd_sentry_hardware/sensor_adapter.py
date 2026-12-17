"""Publish navigation inputs from measured MID360/Point-LIO data only."""
from collections import deque
import copy
import json
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField, Imu
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from lidar_geometry import resolve_body_filter, mid360_quality_mask
from .inertial_check import InertialRotationCheck
from .stream_check import StreamContinuity

from .geometry import (
    PoseHistory, align_map_pose, decode_xyz, decode_mid360_tags, fixed_mount, imu_to_base_pose,
    imu_to_base_twist, inverse, lio_extrinsic, navigation_points,
    navigation_sensor_tf, planar_transform, transform, vector, yaw,
    remove_self_returns,
    MotionMonitor,
)


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1.e-9


def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    return transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def write_pose(pose, matrix):
    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)


def tf_message(parent, child, matrix, stamp):
    out = TransformStamped()
    out.header.frame_id, out.child_frame_id, out.header.stamp = parent, child, stamp
    out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = map(float, matrix[:3, 3])
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    out.transform.rotation.x, out.transform.rotation.y, out.transform.rotation.z, out.transform.rotation.w = map(float, q)
    return out


class SensorAdapter(Node):
    def __init__(self):
        super().__init__('sensor_adapter')
        default_boxes,default_margin=resolve_body_filter()
        defaults = {
            'mount_urdf': '', 'point_lio_config': '',
            'raw_points_topic': '/sensors/mid360/livox/lidar/pointcloud',
            'lio_odom_topic': '/sensors/mid360/aft_mapped_to_init',
            'odom_topic': '/robot/odometry', 'local_odom_topic': '/robot/local_odometry',
            'points_topic': '/robot/lidar/points',
            'initial_pose_topic': '/initialpose', 'status_topic': '/robot/sensors/status',
            'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base_footprint',
            'lidar_frame': 'front_mid360', 'imu_frame': 'mid360_imu',
            'sensor_frame': 'neupan_sensor', 'lio_frame': 'camera_init',
            'lio_child_frame': 'body', 'cloud_height': .506,
            'alignment_required': False, 'initial_pose_set': False,
            'initial_map_pose': [0., 0., 0.], 'max_input_age': 1.,
            'cloud_wait': .2, 'max_extrapolation': .06,
            'self_filter_boxes': default_boxes,
            'self_filter_margin': default_margin,
            'self_filter_yaw_swept': False, 'reference_mode': 'chassis',
            'self_filter_rotation_covered': False,
            'raw_imu_topic': '/sensors/mid360/livox/imu', 'max_input_gap': .25,
            'lio_health_topic':'/sensors/mid360/input_health',
            'require_inertial_rotation_check': False,
            'require_lio_motion_check': True,
            'filter_mid360_quality': False, 'mid360_near_range': .75,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        if self.p['self_filter_rotation_covered'] and (
                self.p['self_filter_yaw_swept'] or float(self.p['self_filter_margin']) != 0.):
            raise ValueError('a final rotation envelope must not be swept or inflated again')
        self.height = float(self.p['cloud_height'])
        self.max_age = float(self.p['max_input_age'])
        self.wait = float(self.p['cloud_wait'])
        if not math.isfinite(float(self.p['mid360_near_range'])) or self.p['mid360_near_range'] < 0.:
            raise ValueError('mid360_near_range must be finite and nonnegative')
        if not all(math.isfinite(value) and value > 0. for value in (self.height, self.max_age, self.wait)):
            raise ValueError('cloud_height, max_input_age and cloud_wait must be positive and finite')
        self.base_lidar = fixed_mount(self.p['mount_urdf'], self.p['base_frame'], self.p['lidar_frame'])
        self.base_imu = self.base_lidar @ inverse(lio_extrinsic(self.p['point_lio_config']))
        self.map_odom = planar_transform(self.p['initial_map_pose'])
        self.height_aligned = False
        self.aligned = bool(self.p['initial_pose_set']) or not bool(self.p['alignment_required'])
        self.alignment_source = ('configured_transform' if self.p['initial_pose_set']
                                 else 'local_mapping_origin' if self.aligned else 'waiting_for_initialpose')
        self.history = PoseHistory(extrapolation=float(self.p['max_extrapolation']))
        self.motion = MotionMonitor()
        self.native_input_fault=None
        self.stream = StreamContinuity(float(self.p['max_input_gap']))
        self.inertial = InertialRotationCheck()
        self.inertial_state = ('waiting_for_raw_imu' if self.p['require_inertial_rotation_check']
                               else 'disabled')
        self.pending_clouds = deque(maxlen=10)
        self.pending_initial_pose = None
        self.counts = dict(raw_clouds=0, lio_odometry=0, odometry=0, clouds=0,
                           rejected_clouds=0, rejected_odometry=0, clock_resets=0,
                           self_returns_removed=0, quality_returns_removed=0)
        self.last_input_wall = dict(odometry=None, points=None)
        self.last_input_stamp = dict(odometry=None, points=None)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        self.static_tf.sendTransform([
            tf_message(self.p['base_frame'], self.p['lidar_frame'], self.base_lidar, now),
            tf_message(self.p['base_frame'], self.p['imu_frame'], self.base_imu, now),
        ])
        self.odom_pub = self.create_publisher(Odometry, self.p['odom_topic'], 10)
        self.local_odom_pub = self.create_publisher(Odometry, self.p['local_odom_topic'], 10)
        self.points_pub = self.create_publisher(PointCloud2, self.p['points_topic'], qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, self.p['status_topic'], 10)
        self.create_subscription(Odometry, self.p['lio_odom_topic'], self.odometry, 20)
        imu_qos = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, self.p['raw_imu_topic'], self.raw_imu, imu_qos)
        self.create_subscription(String,self.p['lio_health_topic'],self.native_health,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PointCloud2, self.p['raw_points_topic'], self.pointcloud,
            QoSProfile(depth=64, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PoseWithCovarianceStamped, self.p['initial_pose_topic'], self.initial_pose, 10)
        self.create_timer(.02, self.drain_clouds)
        self.create_timer(.5, self.status)
        self.get_logger().info('MID360 adapter loaded mount from URDF; waiting for measured Point-LIO and sensor data')

    def valid_stamp(self, stamp):
        now = self.get_clock().now().nanoseconds*1.e-9
        return math.isfinite(stamp) and stamp > 0. and -.1 <= now-stamp <= self.max_age

    def raw_imu(self, message):
        stamp=seconds(message.header.stamp)
        now=self.get_clock().now().nanoseconds*1.e-9
        if not math.isfinite(stamp) or stamp<=0. or stamp>now+.1:
            return
        # Delayed queued samples still prove source continuity. They must not
        # refresh inertial state, but skipping them would manufacture a gap.
        if not self.stream.observe('imu',stamp):
            self.latch_stream_fault()
            return
        if self.valid_stamp(stamp):
            w=message.angular_velocity
            self.inertial.add(stamp,(w.x,w.y,w.z))

    def native_health(self,message):
        try:state=json.loads(message.data)
        except (TypeError,ValueError):return
        fault=state.get('fault') if isinstance(state,dict) else None
        if isinstance(fault,str) and fault:
            self.native_input_fault=fault
            self.stream.fault='native_'+fault
            self.latch_stream_fault()

    def latch_stream_fault(self):
        if not self.stream.fault:return
        self.motion.fault=self.stream.fault
        self.aligned=False
        self.alignment_source=self.stream.fault
        self.pending_clouds.clear()

    def odometry(self, message):
        self.counts['lio_odometry'] += 1
        if getattr(getattr(self,'stream',None),'fault',None):
            self.counts['rejected_odometry'] += 1
            return
        stamp = seconds(message.header.stamp)
        if (message.header.frame_id != self.p['lio_frame'] or
                message.child_frame_id != self.p['lio_child_frame'] or not self.valid_stamp(stamp)):
            self.counts['rejected_odometry'] += 1
            return
        try:
            imu_pose=pose_matrix(message.pose.pose)
            if self.p['require_inertial_rotation_check']:
                self.inertial_state=self.inertial.observe(stamp,imu_pose[:3,:3])
                if self.inertial_state:
                    self.counts['rejected_odometry'] += 1
                    if self.inertial.fault:
                        self.motion.fault=self.inertial.fault
                        self.aligned=False
                        self.alignment_source=self.inertial.fault
                        self.pending_clouds.clear()
                    return
            local_base = imu_to_base_pose(imu_pose, self.base_imu)
            twist = message.twist.twist
            linear, angular = imu_to_base_twist(
                (twist.linear.x, twist.linear.y, twist.linear.z),
                (twist.angular.x, twist.angular.y, twist.angular.z), self.base_imu)
            if (self.p['require_lio_motion_check']
                    and self.motion.observe(stamp, local_base, linear, angular)):
                self.aligned = False
                self.alignment_source = self.motion.fault
                self.pending_clouds.clear()
                self.counts['rejected_odometry'] += 1
                self.get_logger().error('LIO motion fault: '+self.motion.fault+
                    '; navigation inputs stopped; inspect raw odometry and restart after fixing cause',
                    throttle_duration_sec=5.)
                return
            if self.history.add(stamp, local_base, linear, angular):
                self.pending_clouds.clear()
                self.counts['clock_resets'] += 1
                if self.p['alignment_required']:
                    self.aligned = False
                    self.alignment_source = 'waiting_after_lio_clock_reset'
            self.last_input_wall['odometry'] = time.monotonic()
            self.last_input_stamp['odometry'] = stamp
        except (ValueError, TypeError):
            self.counts['rejected_odometry'] += 1
            return
        if not self.height_aligned:
            if self.alignment_source == 'local_mapping_origin':
                # A fresh map starts at the measured footprint, including the
                # horizontal lever arm between the LIO origin and the base.
                self.map_odom = align_map_pose(local_base, (0., 0., 0.))
            self.map_odom[2,3] = -local_base[2,3]
            self.height_aligned = True
        self.apply_initial_pose()
        local = Odometry()
        local.header.stamp = message.header.stamp
        local.header.frame_id, local.child_frame_id = self.p['odom_frame'], self.p['base_frame']
        write_pose(local.pose.pose, local_base)
        local.twist.twist.linear.x, local.twist.twist.linear.y, local.twist.twist.linear.z = map(float, linear)
        local.twist.twist.angular.x, local.twist.twist.angular.y, local.twist.twist.angular.z = map(float, angular)
        # Point-LIO's source does not provide covariance. Leave it unavailable;
        # do not fabricate uncertainty or present this stream as an EKF input.
        self.local_odom_pub.publish(local)
        transforms = [tf_message(self.p['odom_frame'], self.p['base_frame'], local_base, message.header.stamp)]
        if self.aligned:
            out = copy.deepcopy(local)
            out.header.frame_id = self.p['map_frame']
            write_pose(out.pose.pose, self.map_odom @ local_base)
            self.odom_pub.publish(out)
            self.counts['odometry'] += 1
            transforms.append(tf_message(self.p['map_frame'], self.p['odom_frame'], self.map_odom, message.header.stamp))
        self.tf.sendTransform(transforms)
        self.drain_clouds()

    def initial_pose(self, message):
        if message.header.frame_id != self.p['map_frame']:
            self.get_logger().warning('Rejected initial pose: expected map frame')
            return
        try:
            desired = pose_matrix(message.pose.pose)
        except (ValueError, TypeError):
            self.get_logger().warning('Rejected initial pose: invalid position or quaternion')
            return
        self.pending_initial_pose = (message, desired, time.monotonic())
        self.apply_initial_pose()

    def apply_initial_pose(self):
        if self.motion.fault: return
        if self.pending_initial_pose is None:
            return
        message, desired, arrived = self.pending_initial_pose
        if time.monotonic()-arrived > self.max_age:
            self.pending_initial_pose = None
            self.get_logger().warning('Initial pose expired while waiting for matching LIO data')
            return
        if not self.history.rows:
            return
        stamp = seconds(message.header.stamp)
        local = self.history.at(stamp) if stamp else self.history.rows[-1][1]
        if local is None:
            return
        self.map_odom = align_map_pose(local, (desired[0, 3], desired[1, 3], yaw(desired)))
        self.map_odom[2,3] = desired[2,3]-local[2,3]
        self.aligned = True
        self.alignment_source = 'initialpose'
        self.pending_initial_pose = None
        self.pending_clouds.clear()
        self.get_logger().info('Applied map alignment from initialpose; measured local odometry remains unchanged')

    def pointcloud(self, message):
        self.counts['raw_clouds'] += 1
        stamp = seconds(message.header.stamp)
        if (message.header.frame_id != self.p['lidar_frame'] or not math.isfinite(stamp)
                or stamp<=0 or stamp>self.get_clock().now().nanoseconds*1.e-9+.1):
            self.counts['rejected_clouds'] += 1
            return
        if not self.stream.observe('lidar',stamp):
            self.latch_stream_fault()
            self.counts['rejected_clouds'] += 1
            return
        # Observe all received source stamps before discarding stale work.
        # Dropping queued old frames must not manufacture a sensor-time gap.
        if not self.valid_stamp(stamp):
            self.counts['rejected_clouds'] += 1
            return
        self.last_input_wall['points'], self.last_input_stamp['points'] = time.monotonic(), stamp
        if len(self.pending_clouds) == self.pending_clouds.maxlen:
            self.counts['rejected_clouds'] += 1
        self.pending_clouds.append((message, time.monotonic()))
        self.drain_clouds()

    def drain_clouds(self):
        waiting = deque(maxlen=10)
        while self.pending_clouds:
            message, arrived = self.pending_clouds.popleft()
            stamp = seconds(message.header.stamp)
            if time.monotonic()-arrived > self.wait or not self.valid_stamp(stamp):
                self.counts['rejected_clouds'] += 1
                continue
            local = self.history.at(stamp) if self.aligned else None
            if local is None:
                waiting.append((message, arrived))
                continue
            try:
                raw = decode_xyz(message)
                if self.p['filter_mid360_quality']:
                    quality = mid360_quality_mask(raw, decode_mid360_tags(message),
                                                  float(self.p['mid360_near_range']))
                    self.counts['quality_returns_removed'] += int(np.count_nonzero(~quality))
                    raw = raw[quality]
                raw, removed = remove_self_returns(raw, self.base_lidar,
                    self.p['self_filter_boxes'], float(self.p['self_filter_margin']),
                    yaw_swept=bool(self.p['self_filter_yaw_swept']))
                self.counts['self_returns_removed'] += removed
                points = navigation_points(raw, self.base_lidar, local, self.height)
                out = PointCloud2()
                out.header.stamp, out.header.frame_id = message.header.stamp, self.p['sensor_frame']
                out.height, out.width = 1, len(points)
                out.fields = [PointField(name=name, offset=index*4, datatype=PointField.FLOAT32, count=1)
                              for index, name in enumerate(('x', 'y', 'z'))]
                out.point_step, out.row_step = 12, len(points)*12
                out.is_bigendian, out.is_dense = False, True
                out.data = points.astype('<f4').tobytes()
                self.tf.sendTransform(tf_message(self.p['base_frame'], self.p['sensor_frame'],
                    navigation_sensor_tf(local, self.height), message.header.stamp))
                self.points_pub.publish(out)
                self.counts['clouds'] += 1
            except (ValueError, TypeError, BufferError):
                self.counts['rejected_clouds'] += 1
        self.pending_clouds = waiting

    def status(self):
        now = time.monotonic()
        ages = {key: None if value is None else round(now-value, 3)
                for key, value in self.last_input_wall.items()}
        out = String()
        out.data = json.dumps(dict(
            **self.counts, aligned=self.aligned, alignment_required=bool(self.p['alignment_required']),
            motion_fault=self.motion.fault, native_input_fault=self.native_input_fault, stream_fault=self.stream.fault, max_input_gap=self.stream.max_gap,
            alignment_source=self.alignment_source, input_age_seconds=ages,
            input_stamps=self.last_input_stamp, covariance_available=False,
            cloud_waiting=len(self.pending_clouds), map_frame=self.p['map_frame'],
            odom_frame=self.p['odom_frame'], base_frame=self.p['base_frame'],
            lidar_frame=self.p['lidar_frame'], sensor_frame=self.p['sensor_frame'],
            reference_mode=self.p['reference_mode'],
            physical_chassis_yaw_available=self.p['reference_mode']=='chassis',
            self_filter_yaw_swept=bool(self.p['self_filter_yaw_swept']),
            self_filter_rotation_covered=bool(self.p['self_filter_rotation_covered']),
            self_filter_boxes=self.p['self_filter_boxes'],
            self_filter_margin=float(self.p['self_filter_margin']),
            mid360_quality_filter=bool(self.p['filter_mid360_quality']),
            mid360_near_range=float(self.p['mid360_near_range']),
            inertial_rotation_check_required=bool(self.p['require_inertial_rotation_check']),
            lio_motion_check_required=bool(self.p['require_lio_motion_check']),
            inertial_rotation_state=self.inertial_state,
            mount_xyz=self.base_lidar[:3, 3].tolist(),
            mount_rpy_degrees=Rotation.from_matrix(self.base_lidar[:3,:3]).as_euler('xyz', degrees=True).tolist(),
            ready=self.aligned and not self.motion.fault
                and (not self.p['require_inertial_rotation_check'] or self.inertial_state is None)
                and all(value is not None and value <= self.max_age for value in ages.values()),
        ), allow_nan=False)
        self.status_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SensorAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
