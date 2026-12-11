import pytest
from approach import speed_limit


@pytest.mark.parametrize('distance',[.12,.2,.35,.5,1.,1.5,3.])
@pytest.mark.parametrize('maximum,acceleration,latency',[(.6,.6,.35),(1.2,1.2,.41),(2.5,1.2,.41)])
def test_limited_speed_can_stop_after_latency_inside_settling_radius(distance,maximum,acceleration,latency):
    v=speed_limit(distance,maximum,acceleration,latency)
    assert 0<=v<=maximum
    assert v*latency+v*v/(2*acceleration)<=max(0.,distance-.12)+1e-9


def test_stop_limit_decreases_continuously_and_does_not_keep_a_minimum_cruise():
    values=[speed_limit(d,1.2,1.2,.41) for d in [1.5,1.,.5,.35,.2,.12,0.]]
    assert values==sorted(values,reverse=True)
    assert values[-1]==values[-2]==0
