import pytest
from corridor import limits,bilateral_obstacles
import numpy as np


def test_narrow_heading_requires_two_walls_and_not_a_single_corner():
    occupied=np.zeros((100,100),dtype=bool)
    occupied[:,42]=True;occupied[:,57]=True
    assert bilateral_obstacles(occupied,np.array([-2.5,-2.5]),.05,[0.,0.],[0.,1.])
    occupied[:,57]=False
    assert not bilateral_obstacles(occupied,np.array([-2.5,-2.5]),.05,[0.,0.],[0.,1.])
    assert not bilateral_obstacles(occupied,np.array([-2.5,-2.5]),.05,[0.,0.],[0.,0.])


def test_narrow_known_corridor_reduces_comfort_and_speed_not_robot_size():
    value=limits(.4,.30,.05/2**.5,.15,.65,1.2)
    assert value['available']==pytest.approx(.06464466094)
    assert .005<=value['d_min']<value['d_max']<.10
    assert .4<value['speed_cap']<.55


def test_open_area_keeps_original_comfort_and_reference_speed():
    value=limits(2.,.30,.05/2**.5,.15,.65,1.2)
    assert value['d_min']==.15 and value['d_max']==.65 and value['speed_cap']==1.2


def test_larger_available_width_never_reduces_speed_cap():
    values=[limits(d,.30,.035,.15,.65,1.2) for d in [.34,.4,.5,.7,1.,2.]]
    speeds=[v['speed_cap'] for v in values]
    assert speeds==sorted(speeds)
    assert all(0<=v['d_min']<=.15 and v['d_min']<v['d_max']<=.65 for v in values)


def test_extra_minimum_cannot_exceed_certified_70cm_passage_budget():
    value=limits(.35,.30,.05/2**.5,.15,.65,1.2)
    assert 0<value['d_min']<value['available']<.02
    assert value['d_max']<.03
    assert value['speed_cap']<.35
