"""Physical mounting and unknown-chassis-yaw regressions, not MCU guesses."""
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from lidar_geometry import body_self_mask, resolve_body_filter
from fzsd_sentry_hardware.geometry import fixed_mount, inverse, transform, lio_extrinsic, imu_to_base_pose
from fzsd_sentry_hardware.gimbal_geometry import mount_chain, reference_velocity
from test_self_filter_review import reference_collision_points

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('chassis_yaw',[-2.4,-.7,0.,1.2,3.1])
def test_stabilized_gimbal_is_not_mistaken_for_rotating_chassis(chassis_yaw):
    chassis=transform((2.,-1.,0.),Rotation.from_euler('z',chassis_yaw).as_quat())
    bg=mount_chain(ROOT/'config/gimbal_mount_reference.urdf','base_footprint','gimbal_yaw',
                   {'gimbal_yaw_joint':.6-chassis_yaw})
    gl=fixed_mount(ROOT/'config/gimbal_mount_reference.urdf','gimbal_yaw','front_mid360')
    il=lio_extrinsic(ROOT/'config/point_lio_mid360.yaml')
    ni=fixed_mount(ROOT/'config/mid360_gimbal_navigation.urdf','gimbal_navigation_base','front_mid360')@inverse(il)
    nav=imu_to_base_pose(chassis@bg@gl@inverse(il),ni)
    np.testing.assert_allclose(nav[:3,3],[2.,-1.,0.],atol=1e-12)
    np.testing.assert_allclose(nav[:3,:3],Rotation.from_euler('z',.6).as_matrix(),atol=1e-12)
    desired=np.array([.3,-.2]);v=reference_velocity(desired,nav)
    np.testing.assert_allclose(nav[:2,:2]@v,desired,atol=1e-12)


def test_swept_filter_covers_reference_body_at_every_chassis_heading():
    body=reference_collision_points();boxes,margin=resolve_body_filter({'self_filter_margin':.02})
    for angle in np.linspace(-np.pi,np.pi,25):
        rotated=body@Rotation.from_euler('z',angle).as_matrix().T
        assert body_self_mask(rotated,boxes,margin,yaw_swept=True).all()
    # A real low object just outside the all-yaw envelope must survive.
    assert not body_self_mask(np.array([[.45,0.,.12],[.5,0.,.5]]),boxes,margin,yaw_swept=True).any()
