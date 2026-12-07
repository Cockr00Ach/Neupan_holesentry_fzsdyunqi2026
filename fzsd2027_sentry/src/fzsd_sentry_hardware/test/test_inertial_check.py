import numpy as np
from scipy.spatial.transform import Rotation
from fzsd_sentry_hardware.inertial_check import InertialRotationCheck


def exercise(rate, gyro, start=0.):
    check=InertialRotationCheck()
    states=[]
    for t in np.arange(1.,2.01,.01):
        check.add(float(t),gyro)
        if int(round(t*100))%5==0:
            states.append(check.observe(float(t),Rotation.from_euler('z',start+rate*(t-1)).as_matrix()))
    return check,states


def test_actual_rotation_and_wrapped_yaw_do_not_raise_fault():
    check,states=exercise(3.,[0.,0.,3.],start=3.)
    assert check.fault is None and states[-1] is None


def test_stationary_gyro_cannot_justify_fast_lio_heading_drift():
    check,states=exercise(2.,[0.,0.,0.])
    assert check.fault=='lio_rotation_disagrees_with_raw_imu'
    assert states[-1]==check.fault
    assert check.observe(2.1,np.eye(3))==check.fault


def test_missing_or_gapped_gyro_is_not_silently_treated_as_stationary():
    check=InertialRotationCheck()
    check.observe(1.,np.eye(3))
    assert check.observe(1.6,np.eye(3))=='waiting_for_raw_imu_coverage'
    check.add(1.,[0,0,0]);check.add(1.6,[0,0,0])
    assert check.observe(1.6,np.eye(3))=='raw_imu_gap'
    assert check.fault is None


def test_tilted_sensor_gyro_norm_does_not_require_a_second_mount_rotation():
    gyro=Rotation.from_euler('x',-np.pi/4).apply([0,0,2.])
    check,states=exercise(2.,gyro)
    assert check.fault is None and states[-1] is None
