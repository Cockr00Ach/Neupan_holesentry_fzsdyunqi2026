"""One geometry profile drives both Gazebo mounting and pure scan processing."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from lidar_geometry import resolve_body_filter, fixed_mount

ROOT=Path(__file__).resolve().parents[1]


def load_sim_lidar(filename):
    path=Path(filename).expanduser().resolve()
    config=yaml.safe_load(path.read_text())
    urdf=Path(config.get('mount_urdf','robot_mid360.urdf'))
    if not urdf.is_absolute(): urdf=path.parent/urdf
    root=ET.parse(urdf).getroot()
    joint=next(j for j in root.findall('joint') if j.find('child').get('link')=='front_mid360')
    origin=joint.find('origin')
    gimbal=config.get('reference_mode')=='gimbal'
    xyz=np.asarray(config.get('xyz',[float(v) for v in origin.get('xyz').split()]),dtype=float)
    rpy=np.asarray(config.get('rpy',[float(v) for v in origin.get('rpy').split()]),dtype=float)
    if gimbal:
        if 'xyz' in config or 'rpy' in config:
            raise ValueError('gimbal profile mounting edits belong in its URDF; xyz/rpy overrides would desynchronize the full reference chain')
        from scipy.spatial.transform import Rotation
        mount=fixed_mount(urdf,'gimbal_navigation_base','front_mid360')
        xyz,rpy=mount[:3,3],Rotation.from_matrix(mount[:3,:3]).as_euler('xyz')
    if xyz.shape!=(3,) or rpy.shape!=(3,) or not np.isfinite(np.r_[xyz,rpy]).all():
        raise ValueError('LiDAR xyz/rpy must be three finite metres/radians each')
    boxes,margin=resolve_body_filter(config,path.parent)
    low=float(config.get('vertical_min_deg',-7));high=float(config.get('vertical_max_deg',52))
    if not np.isfinite([low,high]).all() or not -90 < low < high < 90:
        raise ValueError('vertical FOV must satisfy -90 < min < max < 90 degrees')
    xyz_chassis=xyz-np.array([0.,0.,.076])
    params={'raw_mounted_points':True,'sensor_mount_xyz':xyz.tolist(),'sensor_mount_rpy':rpy.tolist(),
            'sensor_self_boxes':[float(x) for x in boxes],
            'sensor_self_margin':margin,
            'lidar_height':float(config.get('cloud_height',.506)),
            'ground_clearance':float(config.get('min_obstacle_height',.04)),
            'mapping_floor_tolerance':float(config.get('ground_tolerance',.025)),
            'points_body_filtered':True,'fit_local_ground':True,'expected_points_frame':'',
            'ground_filter_mode':str(config.get('ground_filter_mode','plane'))}
    if gimbal:
        swept=bool(config.get('self_filter_yaw_swept',True))
        if config.get('self_filter_rotation_covered') and (swept or margin!=0.):
            raise ValueError('final rotation envelope must not be swept or inflated again')
        params.update(sensor_self_rotation_covered=bool(config.get('self_filter_rotation_covered',False)),sensor_self_yaw_swept=swept,navigation_reference='gimbal',base_frame='gimbal_navigation_base')
    sdf={'global_lidar_pose':' '.join(str(float(x)) for x in np.r_[xyz_chassis,rpy]),
         'global_lidar_sensor_z':'0',
         'global_lidar_min_angle':str(np.deg2rad(float(config.get('vertical_min_deg',-7)))),
         'global_lidar_max_angle':str(np.deg2rad(float(config.get('vertical_max_deg',52))))}
    for key,default in [('horizontal_samples',400),('vertical_samples',32),('update_rate',10)]:
        value=float(config.get(key,default))
        if not np.isfinite(value) or value<=0 or (key!='update_rate' and value!=int(value)):
            raise ValueError('invalid LiDAR sampling '+key)
        sdf['global_lidar_'+key]=str(int(value) if key!='update_rate' else value)
    if gimbal:
        sdf['global_lidar_parent']='gimbal_yaw'
        sdf['global_lidar_pose']=origin.get('xyz')+' '+origin.get('rpy')
    return params,sdf


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config');parser.add_argument('--output',required=True)
    args=parser.parse_args()
    params,sdf=load_sim_lidar(args.config)
    output=Path(args.output);output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}},sort_keys=False))
    print(json.dumps({'bridge_params':str(output),'gazebo_mount':sdf,'xyz':params['sensor_mount_xyz'],
                      'rpy':params['sensor_mount_rpy']},indent=2))


if __name__=='__main__':main()
