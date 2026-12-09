"""Read the standalone sensor profile without importing ROS or opening devices."""
import ipaddress
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from lidar_geometry import resolve_body_filter

ROOT = Path(__file__).resolve().parents[1]


def load_profile(filename):
    path = Path(filename).expanduser().resolve()
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError('sensor profile must be a YAML mapping')
    for key in ('network_config', 'point_lio_config', 'mount_urdf'):
        target = Path(data[key]).expanduser()
        target = target if target.is_absolute() else path.parent / target
        data[key] = str(target.resolve(strict=True))
    network = json.loads(Path(data['network_config']).read_text())
    devices = network.get('lidar_configs', [])
    if len(devices) != 1:
        raise ValueError('the Point-LIO input requires exactly one MID360, not merged sensors')
    data['lidar_ip'] = str(ipaddress.IPv4Address(devices[0]['ip']))
    host = network['MID360']['host_net_info']
    data['host_ip'] = str(ipaddress.IPv4Address(host['point_data_ip']))
    if any(host[key] != data['host_ip'] for key in ('cmd_data_ip', 'push_msg_ip', 'imu_data_ip')):
        raise ValueError('all MID360 host data IPs must match the configured host IP')
    if any(float(value) != 0. for value in devices[0].get('extrinsic_parameter', {}).values()):
        raise ValueError('SDK extrinsics must stay zero; mounting is applied once by the adapter')
    parameters = yaml.safe_load(Path(data['point_lio_config']).read_text())['/**']['ros__parameters']
    if parameters['preprocess']['lidar_type'] != 1 or not parameters['mapping']['imu_en']:
        raise ValueError('this profile requires Livox CustomMsg and the MID360 IMU')
    rotation = np.asarray(parameters['mapping']['extrinsic_R'], dtype=float).reshape(3, 3)
    if not np.isfinite(rotation).all() or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or np.linalg.det(rotation) < .999:
        raise ValueError('invalid LiDAR-to-IMU rotation')
    ET.parse(data['mount_urdf'])
    values = np.asarray(data.get('initial_map_pose', [0., 0., 0.]), dtype=float)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError('initial_map_pose must contain finite x, y, yaw')
    if not .05 < float(data.get('cloud_height', .506)) < 3.:
        raise ValueError('cloud_height must be between .05 and 3 metres')
    data['namespace'] = '/' + str(data.get('namespace', '/sensors/mid360')).strip('/')
    mode = data.get('reference_mode','chassis')
    if mode not in ('chassis','gimbal'):
        raise ValueError('reference_mode must be chassis or gimbal')
    covered = bool(data.get('self_filter_rotation_covered', False))
    swept = bool(data.get('self_filter_yaw_swept', False))
    if covered:
        _, margin = resolve_body_filter(data, path.parent)
        if swept or margin != 0.:
            raise ValueError('a final rotation envelope must not be swept or inflated again')
    if mode == 'gimbal' and (data.get('base_frame') != 'gimbal_navigation_base'
                            or not (swept or covered)):
        raise ValueError('gimbal reference needs an explicit navigation frame and swept filtering or a final rotation envelope')
    data['profile_path'] = str(path)
    return data


def host_addresses():
    result = subprocess.run(['ip', '-j', 'address', 'show'], capture_output=True, text=True, check=True)
    return sorted({address['local'] for interface in json.loads(result.stdout)
                   for address in interface.get('addr_info', []) if address['family'] == 'inet'})


def require_host_address(profile):
    addresses = host_addresses()
    if profile['host_ip'] not in addresses:
        raise ValueError(f"MID360 host IP {profile['host_ip']} is not assigned to this computer; "
                         f"current IPv4 addresses: {', '.join(addresses)}")
