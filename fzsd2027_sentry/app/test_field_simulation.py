"""The field simulator must expose the tilted sensor's actual blind side."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from lidar_geometry import fixed_mount
from runtime.sensor_config import load_profile
from runtime.sim_lidar import load_sim_lidar
ROOT=Path(__file__).resolve().parents[1]


def test_field_simulation_uses_same_mount_filter_and_ground_threshold():
    sensor=load_profile(ROOT/'config/mid360.yaml')
    sim,sdf=load_sim_lidar(ROOT/'config/sim_mid360_field.yaml')
    mount=fixed_mount(sensor['mount_urdf'],sensor['base_frame'],'front_mid360')
    np.testing.assert_allclose(sim['sensor_mount_xyz'],mount[:3,3])
    np.testing.assert_allclose(Rotation.from_euler('xyz',sim['sensor_mount_rpy']).as_matrix(),mount[:3,:3])
    assert not sim['sensor_self_yaw_swept'] and sim['sensor_self_margin']==0.
    assert sim['ground_clearance']==.10 and sim['ground_filter_mode']=='terrain'
    assert sdf['global_lidar_parent']=='gimbal_yaw'
    assert int(sdf['global_lidar_horizontal_samples'])*int(sdf['global_lidar_vertical_samples'])*float(sdf['global_lidar_update_rate'])==200000


def test_left_low_target_visible_right_low_target_outside_actual_sensor_fov():
    sim,_=load_sim_lidar(ROOT/'config/sim_mid360_field.yaml')
    mount=fixed_mount(ROOT/'config/mid360_gimbal_calibrated.urdf','gimbal_navigation_base','front_mid360')
    body=np.array([[0.,1.2,.12],[0.,-1.2,.12],[0.,-1.2,1.5]])
    raw=(body-mount[:3,3])@mount[:3,:3]
    elevation=np.degrees(np.arctan2(raw[:,2],np.linalg.norm(raw[:,:2],axis=1)))
    assert -7<elevation[0]<52 and elevation[1]<-7
    assert -7<elevation[2]<52  # don't invent a blanket half-plane mask for tall walls


def test_fixture_rasterization_preserves_aligned_70cm_passage_and_thin_post():
    from runtime.generate_perception_map import box_coverage
    from global_planner import GlobalPlanner
    resolution=.05
    coordinates=-6+(np.arange(240)+.5)*resolution
    xx,yy=np.meshgrid(coordinates,coordinates)
    occupied=np.zeros(xx.shape,dtype=bool)
    for side in [-1,1]:
        occupied|=box_coverage(xx,yy,2.7+side*.4,0.,.1,3.2,resolution)
    planner=GlobalPlanner.from_obstacle_mask(occupied,resolution,[-6.,-6.],inflation_radius=.30)
    planner.preferred_clearance=.55
    path=planner.plan((2.7,-2.6),(2.7,2.6))
    assert path
    assert sum(np.linalg.norm(np.subtract(a[:2],b[:2])) for a,b in zip(path,path[1:]))<5.6
    assert all(planner.segment_free(a,b) for a,b in zip(path,path[1:]))
    thin=box_coverage(xx,yy,1.31,0.,.04,.04,resolution)
    assert thin.any()
    # Every occupied cell intersects the actual object; mere edge touch is free.
    assert np.all(abs(xx[thin]-1.31)<.02+.025)
    assert np.all(abs(yy[thin])<.02+.025)
