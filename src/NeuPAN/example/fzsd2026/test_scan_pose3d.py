"""Terrain scans use source-time translation and roll/pitch/yaw, not latest yaw."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from scan_pose3d import pose3d_at_time,rotation_matrix,sensor_points_in_world


def row(t, xyz, q, velocity=(0.,0.,0.),omega=(0.,0.,0.)):
    return (t,*xyz,*q,*velocity,*omega)


def test_full_pose_interpolation_preserves_ramp_pitch_and_elevation():
    a = row(1.,(1.,2.,.276),Rotation.from_euler('xyz',(0.,0.,.2)).as_quat())
    b = row(2.,(2.,3.,.479),Rotation.from_euler('xyz',(0.,math.radians(10),.2)).as_quat())
    xyz,q = pose3d_at_time([a,b],1.5)
    np.testing.assert_allclose(xyz,(1.5,2.5,.3775))
    np.testing.assert_allclose(rotation_matrix(q),Rotation.from_euler('xyz',(0.,math.radians(5),.2)).as_matrix(),atol=1e-10)


def test_shortest_orientation_arc_and_quaternion_sign_are_equivalent():
    a = Rotation.from_euler('z',math.radians(179)).as_quat()
    b = Rotation.from_euler('z',math.radians(-179)).as_quat()
    _,q = pose3d_at_time([row(1.,(0.,0.,0.),a),row(2.,(0.,0.,0.),-b)],1.5)
    np.testing.assert_allclose(rotation_matrix(q),Rotation.from_euler('z',math.pi).as_matrix(),atol=1e-10)


def test_future_extrapolation_uses_body_velocity_on_the_slope_and_expires():
    q = Rotation.from_euler('y',math.radians(10)).as_quat()
    history = [row(1.,(0.,0.,.276),q,(1.,0.,0.))]
    xyz,_ = pose3d_at_time(history,1.05)
    np.testing.assert_allclose(xyz,np.array((0.,0.,.276))+Rotation.from_quat(q).apply((.05,0.,0.)))
    assert pose3d_at_time(history,.9) is None
    assert pose3d_at_time(history,1.061) is None


def test_body_angular_velocity_extrapolates_all_three_axes():
    start = Rotation.from_euler('xyz',(.1,.2,.3))
    omega = np.array((.2,-.4,.6))
    _,q = pose3d_at_time([row(1.,(0.,0.,0.),start.as_quat(),omega=omega)],1.04)
    np.testing.assert_allclose(rotation_matrix(q),(start*Rotation.from_rotvec(omega*.04)).as_matrix(),atol=1e-10)


def test_full_sensor_transform_matches_physical_mount_on_tilted_chassis():
    q = Rotation.from_euler('xyz',(.05,-.17,.8)).as_quat()
    points = np.array([[1.,0.,-.5],[5.,2.,0.]])
    position = np.array((4.7,10.9,.382))
    world = sensor_points_in_world(points,position,q)
    np.testing.assert_allclose(world,Rotation.from_quat(q).apply(points+(0.,0.,.43))+position)
    # A yaw-only projection has a material range-dependent XY error here.
    yaw_only = Rotation.from_euler('z',.8).apply(points+(0.,0.,.43))+position
    assert np.linalg.norm(world[-1,:2]-yaw_only[-1,:2]) > .03


def test_invalid_pose_samples_are_rejected():
    assert pose3d_at_time([row(1.,(0.,0.,0.),(0.,0.,0.,0.))],1.) is None
    assert pose3d_at_time([row(1.,(float('nan'),0.,0.),(0.,0.,0.,1.))],1.) is None
