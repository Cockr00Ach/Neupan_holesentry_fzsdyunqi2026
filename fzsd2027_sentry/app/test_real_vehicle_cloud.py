"""Real mounting, chassis-centred self returns and 3-D mapping regressions."""
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
import yaml

from real_cloud import ground_relative
from mapping_evidence import endpoint_evidence
from fzsd_sentry_hardware.geometry import (
    transform, inverse, imu_to_base_pose, remove_self_returns, navigation_points,
)
from web.map_builder import GridMapper
from lidar_geometry import process_scan, mounting_transform
from fzsd_sentry_hardware.geometry import MotionMonitor
from runtime.sim_lidar import load_sim_lidar
from lidar_geometry import fixed_mount


def test_measured_tilted_floor_uses_calibrated_real_mount_and_keeps_low_obstacles():
    root = Path(__file__).resolve().parents[1]
    # Actual domain-0 returns captured before calibration, already levelled by
    # Point-LIO. The selected floor band is documented in the capture report.
    data = np.load(root/'verification/2026-12-08/ground_calibration/measured_cloud_before.npz')
    points, floor = data['points'], data['floor_mask']
    before, plane_before = ground_relative(points)
    assert np.mean(before[floor, 2] >= .04) > .70

    profile = yaml.safe_load((root/'config/mid360.yaml').read_text())
    old = fixed_mount(root/'config/mid360_gimbal_navigation.urdf',
                      'gimbal_navigation_base', 'front_mid360')
    new = fixed_mount(root/'config'/profile['mount_urdf'],
                      profile['base_frame'], 'front_mid360')
    # This historical fixture is ALREADY gravity-levelled. The 12-13
    # roll/pitch calibration must not be retroactively applied to it again.
    # Only the unchanged 12-08 translation correction is replayed below.
    np.testing.assert_allclose(new[:3,:3].T @ new[:3,:3], np.eye(3), atol=1e-10)
    assert np.isclose(np.linalg.det(new[:3,:3]),1.)
    np.testing.assert_allclose(new[:2, 3], old[:2, 3])
    # Use the measured base attitude to propagate the physical translation,
    # including its XY effect; never adjust only the rendered/map obstacle Z.
    rotation = Rotation.from_euler('xyz', data['base_rpy_degrees'], degrees=True).as_matrix()
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    shift = Rotation.from_euler('z', -yaw).as_matrix() @ rotation @ (new[:3, 3]-old[:3, 3])
    curb = np.array([[1.5, .6, .05], [2., .7, .12], [2.5, .8, .18]])
    curb[:, 2] += np.column_stack([curb[:, :2], np.ones(3)]) @ data['floor_plane_before']
    corrected, plane = ground_relative(np.vstack([points, curb])+shift)
    assert abs(plane[2]) < .01
    assert np.mean(corrected[:-3][floor, 2] >= .04) < .005
    np.testing.assert_allclose(corrected[-3:, 2], [.05, .12, .18], atol=.005)
    evidence = endpoint_evidence(corrected[-3:], ground_clearance=.04,
                                 ground_tolerance=.025, footprint_radius=0.)
    assert len(evidence) == 3 and np.all(evidence[:, 3] == 1.)


def test_offset_lidar_turns_but_vehicle_origin_does_not_orbit():
    # Includes nonzero y even though the available old description has y=0.
    mount = transform((.16, -.12, .256), Rotation.from_euler('xyz', [-np.pi/4, 0, np.pi/2]).as_quat())
    lidar_imu = transform((-.011, -.02329, .04412))
    base_imu = mount @ inverse(lidar_imu)
    sensor_positions = []
    for angle in np.linspace(-np.pi, np.pi, 73):
        base = transform((2., -3., 0.), Rotation.from_euler('z', angle).as_quat())
        measured_imu = base @ base_imu
        recovered = imu_to_base_pose(measured_imu, base_imu)
        np.testing.assert_allclose(recovered, base, atol=1e-12)
        sensor_positions.append((base @ mount)[:2,3])
    assert np.ptp(np.array(sensor_positions)[:,0]) > .39


def test_self_filter_uses_chassis_xyz_before_tilt_and_keeps_nearby_wall():
    mount = transform((.16,-.12,.256), Rotation.from_euler('xyz',[-np.pi/4,0,np.pi/2]).as_quat())
    body = np.array([[.29,.24,.5],[-.29,-.24,.02],[0.,0.,.55],[.36,0.,.15],[1.,0.,0.]])
    lidar = (body-mount[:3,3])@mount[:3,:3]
    original = lidar.copy()
    filtered, count = remove_self_returns(lidar,mount,[-.30,-.25,-.03,.30,.25,.60],.02)
    assert count == 3
    np.testing.assert_allclose(filtered,lidar[3:])
    np.testing.assert_array_equal(lidar,original)
    for tilt in (-.3,0.,.3):
        pose = transform(orientation=Rotation.from_euler('xyz',[tilt,.1,.7]).as_quat())
        assert len(navigation_points(filtered,mount,pose,.506)) == 2


def test_ground_fit_preserves_low_curb_height_instead_of_extruding_wall():
    x,y = np.meshgrid(np.linspace(-3,3,61), np.linspace(-3,3,61))
    xy = np.column_stack([x.ravel(),y.ravel()])
    floor = np.column_stack([xy,.035*xy[:,0]-.02*xy[:,1]+.015])
    curb = np.array([[1.,1.,.035-.02+.015+.18],[2.,1.,.07-.02+.015+.18]])
    corrected, plane = ground_relative(np.vstack([floor,curb]))
    np.testing.assert_allclose(plane,[.035,-.02,.015],atol=1e-10)
    np.testing.assert_allclose(corrected[-2:,2],.18,atol=1e-10)
    evidence = endpoint_evidence(corrected,footprint_radius=0.)
    assert np.count_nonzero(evidence[:,3]==1.)==2
    assert np.max(evidence[evidence[:,3]==1.,2]) < .181


def test_flat_raised_surface_is_not_relabelled_as_floor():
    x,y = np.meshgrid(np.linspace(-3,3,30),np.linspace(-3,3,30))
    points=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.11)])
    corrected, plane=ground_relative(points)
    np.testing.assert_array_equal(plane,[0.,0.,0.])
    np.testing.assert_allclose(corrected[:,2],.11)


def test_unconfirmed_obstacles_stay_unknown_and_free_clears_support():
    m=GridMapper(.05,(4.,4.),(0.,0.),obstacle_confirmations=3)
    obstacle=np.array([[1.,0.,.18]])
    gx,gy=m.world_to_cell(obstacle[0,:2])
    m.update_observations(obstacle,None)
    assert not m.occupied()[gy,gx] and not m.free()[gy,gx]
    m.update_observations(obstacle,None)
    assert not m.occupied()[gy,gx]
    m.update_observations(obstacle,None)
    assert m.occupied()[gy,gx]
    m.update_observations(None,obstacle)
    assert not m.occupied()[gy,gx]
    m.update_observations(obstacle,None)
    assert not m.occupied()[gy,gx]


def test_real_and_sim_use_same_geometry_for_every_mount_and_heading():
    body=np.array([[0.,0.,.2],[1.,1.,0.],[2.,0.,.18],[2.,2.,.8]])
    boxes=[-.30,-.25,-.03,.30,.25,.60]
    for xyz in ((.16,0.,.256),(.16,-.12,.256),(-.2,.15,.4)):
        mount=mounting_transform(xyz,[-np.pi/4,0.,np.pi/2])
        raw=(body-mount[:3,3])@mount[:3,:3]
        for heading in np.linspace(-np.pi,np.pi,17):
            base=transform(orientation=Rotation.from_euler('xyz',[.04,-.08,heading]).as_quat())
            sim, removed=process_scan(raw,mount,base[:3,:3],boxes)
            real_raw, real_removed=remove_self_returns(raw,mount,boxes)
            real=navigation_points(real_raw,mount,base,.506)
            assert removed==real_removed==1
            np.testing.assert_allclose(sim,real,atol=1e-12)


def test_pose_jump_latches_and_cannot_be_hidden_by_following_bad_samples():
    monitor=MotionMonitor()
    assert monitor.observe(1.,transform(),np.zeros(3),np.zeros(3)) is None
    fault=monitor.observe(1.02,transform((10000.,0.,0.)),np.zeros(3),np.zeros(3))
    assert fault
    assert monitor.observe(1.04,transform((10000.01,0.,0.)),np.zeros(3),np.zeros(3))==fault


def test_stationary_base_can_rotate_through_complete_turns_without_motion_fault():
    monitor=MotionMonitor()
    for stamp in np.arange(1.,6.,.02):
        pose=transform((2.,3.,0.),Rotation.from_euler('z',(stamp-1)*3.).as_quat())
        assert monitor.observe(stamp,pose,np.zeros(3),np.array([0.,0.,3.])) is None


def test_sim_profile_overrides_drive_model_and_processing_together(tmp_path):
    from pathlib import Path
    import yaml
    root=Path(__file__).resolve().parents[1]
    profile=tmp_path/'sim.yaml'
    profile.write_text(yaml.safe_dump({'mount_urdf':str(root/'config/robot_mid360.urdf'),
        'xyz':[.16,-.12,.256],'rpy':[-np.pi/4,.1,.2]}))
    params,sdf=load_sim_lidar(profile)
    np.testing.assert_allclose(params['sensor_mount_xyz'],[.16,-.12,.256])
    physical=np.fromstring(sdf['global_lidar_pose'],sep=' ')
    np.testing.assert_allclose(physical[:3]+[0.,0.,.076],params['sensor_mount_xyz'])
    np.testing.assert_allclose(physical[3:],params['sensor_mount_rpy'])
    assert sdf['global_lidar_sensor_z']=='0'


def test_sensor_housing_nearfield_is_rejected_without_erasing_far_returns():
    from lidar_geometry import valid_sensor_returns
    points=np.array([[.03,0.,0.],[.099,0.,0.],[.11,0.,0.],[2.,0.,.1],[np.nan,0.,0.]])
    np.testing.assert_allclose(valid_sensor_returns(points),points[[2,3]])
