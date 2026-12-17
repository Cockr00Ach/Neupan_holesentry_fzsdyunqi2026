"""MID360 + Point-LIO + the navigation input adapter, without any controller."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from fzsd_sentry_hardware.geometry import fixed_mount
from lidar_geometry import resolve_body_filter


def setup(context):
    path = Path(LaunchConfiguration('config_file').perform(context)).expanduser().resolve()
    profile = yaml.safe_load(path.read_text())
    base_frame = LaunchConfiguration('base_frame').perform(context) or profile.get('base_frame','base_footprint')
    def asset(key):
        value = Path(profile[key]).expanduser()
        return str((value if value.is_absolute() else path.parent / value).resolve(strict=True))
    namespace = '/' + str(profile.get('namespace', 'sensors/mid360')).strip('/')
    body_boxes,body_margin=resolve_body_filter(profile,path.parent)
    sensor = Node(
        package='fzsd_sentry_hardware', executable='sensor_adapter', name='sensor_adapter',
        output='screen', parameters=[{
            'use_sim_time': False, 'mount_urdf': asset('mount_urdf'),
            'point_lio_config': asset('point_lio_config'),
            'raw_points_topic': namespace + '/livox/lidar/pointcloud',
            'lio_odom_topic': namespace + '/aft_mapped_to_init',
            'odom_topic': LaunchConfiguration('odom_topic').perform(context),
            'points_topic': LaunchConfiguration('points_topic').perform(context),
            'map_frame': LaunchConfiguration('map_frame').perform(context),
            'odom_frame': LaunchConfiguration('odom_frame').perform(context),
            'base_frame': base_frame,
            'cloud_height': float(profile.get('cloud_height', .506)),
            'self_filter_boxes': body_boxes,
            'self_filter_margin': body_margin,
            'self_filter_yaw_swept': bool(profile.get('self_filter_yaw_swept',False)),
            'self_filter_rotation_covered': bool(profile.get('self_filter_rotation_covered',False)),
            'reference_mode': str(profile.get('reference_mode','chassis')),
            'raw_imu_topic': namespace+'/livox/imu',
            'lio_health_topic':namespace+'/input_health',
            'max_input_gap': float(profile.get('max_input_gap',.25)),
            'require_inertial_rotation_check': bool(profile.get('require_inertial_rotation_check',False)),
            'require_lio_motion_check': bool(profile.get('require_lio_motion_check',True)),
            'filter_mid360_quality': bool(profile.get('filter_mid360_quality',False)),
            'mid360_near_range': float(profile.get('mid360_near_range',.75)),
            'alignment_required': LaunchConfiguration('alignment_required').perform(context).lower() == 'true',
            'initial_map_pose': [float(x) for x in profile.get('initial_map_pose', [0., 0., 0.])],
            'initial_pose_set': bool(profile.get('initial_pose_set', False)),
        }])
    mount = fixed_mount(asset('mount_urdf'), base_frame, 'front_mid360')
    lio = Node(package='point_lio', executable='pointlio_mapping', name='point_lio',
               namespace=namespace, output='screen',
               parameters=[asset('point_lio_config'), {'use_sim_time': False,
                   'preprocess.self_filter': True,
                   'common.max_input_gap': float(profile.get('max_input_gap',.25)),
                   'preprocess.max_scan_span': float(profile.get('max_scan_span',.25)),
                   'preprocess.filter_mid360_quality': bool(profile.get('filter_mid360_quality',False)),
                   'preprocess.mid360_near_range': float(profile.get('mid360_near_range',.75)),
                   'preprocess.base_rotation': mount[:3,:3].reshape(-1).tolist(),
                   'preprocess.base_translation': mount[:3,3].tolist(),
                   'preprocess.self_boxes': body_boxes,
                   'preprocess.self_yaw_swept': bool(profile.get('self_filter_yaw_swept',False)),
                   'preprocess.self_margin': body_margin}])
    nodes = [sensor, lio]
    driver = None
    if LaunchConfiguration('start_driver').perform(context).lower() == 'true':
        driver = Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_ros_driver2', namespace=namespace, output='screen',
            parameters=[{'use_sim_time': False, 'xfer_format': 4, 'multi_topic': 0,
                         'data_src': 0, 'output_data_type': 0,
                         'publish_freq': float(profile.get('publish_freq', 50.)),
                         'frame_id': 'front_mid360', 'imu_frame_id': 'mid360_imu',
                         'user_config_path': asset('network_config'),
                         'cmdline_input_bd_code': 'livox0000000001', 'lvx_file_path': ''}])
        nodes.append(driver)
    warmup = Node(package='fzsd_sentry_hardware', executable='sensor_stream_warmup',
                  name='sensor_stream_warmup', namespace=namespace, output='screen',
                  parameters=[{'use_sim_time':False,'stable_seconds':2.,
                               'max_gap':float(profile.get('max_input_gap',.25)), 'timeout':30.}])
    def after_warmup(event, context):
        if event.returncode == 0:
            return [sensor, lio]
        return [EmitEvent(event=Shutdown(reason='MID360 streams did not become continuous'))]
    # A failed device/estimator must not leave a partial pipeline looking alive.
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='sensor pipeline process exited'))]))
        for node in nodes]
    return handlers + [RegisterEventHandler(OnProcessExit(
        target_action=warmup,on_exit=after_warmup))] + ([driver] if driver is not None else []) + [warmup]


def generate_launch_description():
    root = Path(os.environ.get('SENTRY_ROOT', str(Path(get_package_prefix('fzsd_sentry_hardware')).parents[1])))
    defaults = {'config_file': str(root / 'config/mid360.yaml'), 'start_driver': 'true',
                'alignment_required': 'false', 'odom_topic': '/robot/odometry',
                'points_topic': '/robot/lidar/points', 'map_frame': 'map',
                'odom_frame': 'odom', 'base_frame': ''}
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value)
                              for key, value in defaults.items()] + [OpaqueFunction(function=setup)])
