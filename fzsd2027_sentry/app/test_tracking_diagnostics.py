import math
import numpy as np
from tracking_diagnostics import snapshot


def test_world_vectors_agree_for_sideways_navigation_reference():
    history=[(1.,0.,0.),(1.2,0.,.1)]
    out=snapshot([0.,.1,math.pi/2],[.5,0.],history,[np.array([0.,.1,0.]),np.array([0.,.15,0.])],1.22)
    np.testing.assert_allclose(out['command_world'],[0.,.5],atol=1e-9)
    np.testing.assert_allclose(out['position_velocity_world'],[0.,.5])
    assert out['command_to_prediction_deg']==0. and out['command_to_position_deg']==0.


def test_opposite_displacement_is_visible_but_stale_pose_is_not_fabricated():
    history=[(1.,0.,0.),(1.2,-.1,0.)]
    out=snapshot([-.1,0.,0.],[.5,0.],history,None,1.22)
    assert abs(out['command_to_position_deg'])==180.
    out=snapshot([-.1,0.,0.],[.5,0.],history,None,2.)
    assert out['position_velocity_world'] is None and out['command_to_position_deg'] is None


def test_stopped_command_has_no_meaningful_angle_error():
    out=snapshot([0.,0.,0.],[0.,0.],[(1.,0.,0.),(1.2,.1,0.)],None,1.2)
    assert out['command_to_position_deg'] is None
