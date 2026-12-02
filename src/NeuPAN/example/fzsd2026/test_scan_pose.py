"""A turning chassis must transform a scan using its acquisition-time pose."""
import numpy as np
from scan_pose import pose_at_time


def test_scan_time_interpolates_translation_and_rotation_instead_of_latest_pose():
    history=[(1.,0.,0.,0.,2.,1.,2.),(1.1,.2,.1,.2,2.,1.,2.)]
    pose=pose_at_time(history,1.05)
    np.testing.assert_allclose(pose,[.1,.05,.1],atol=1e-12)
    ray=np.array([12.,0.])
    world=np.array([[np.cos(pose[2]),-np.sin(pose[2])],
                    [np.sin(pose[2]),np.cos(pose[2])]])@ray+pose[:2]
    expected=np.array([12*np.cos(.1)+.1,12*np.sin(.1)+.05])
    np.testing.assert_allclose(world,expected)
    assert np.linalg.norm(world-(np.array([12*np.cos(.2),12*np.sin(.2)])+[.2,.1]))>1.


def test_wrap_through_pi_uses_short_rotation():
    a=np.deg2rad(179.);b=np.deg2rad(-179.)
    pose=pose_at_time([(0.,0.,0.,a,0.,0.,0.),(1.,0.,0.,b,0.,0.,0.)],.5)
    assert abs(abs(pose[2])-np.pi)<1e-12


def test_only_short_bounded_future_extrapolation_is_allowed():
    sample=[(2.,1.,2.,.3,.5,-.2,1.)]
    np.testing.assert_allclose(pose_at_time(sample,2.04),[1.02,1.992,.34])
    assert pose_at_time(sample,2.061) is None
    assert pose_at_time(sample,1.99) is None
    assert pose_at_time([],2.) is None
    assert pose_at_time(sample,float('nan')) is None


def test_exact_sample_and_stationary_history():
    samples=[(1.,4.,5.,.7,0.,0.,0.),(2.,4.,5.,.7,0.,0.,0.)]
    for t in (1.,1.2,2.,2.05):
        np.testing.assert_allclose(pose_at_time(samples,t),[4.,5.,.7])
