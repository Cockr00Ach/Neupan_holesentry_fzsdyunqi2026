"""Simulation heading obeys angular limits without changing real robot defaults."""
import math,sys
from pathlib import Path
import numpy as np
import pytest
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'runtime'))
from travel_heading import TravelHeading,wrap,corridor_direction
from sim_speed import configure


def test_heading_takes_short_angle_and_respects_rate_and_acceleration():
    heading=TravelHeading();heading.update((0.,0.),math.radians(179),.02)
    rates=[];angles=[]
    for _ in range(200):
        heading.update((math.cos(math.radians(-179)),math.sin(math.radians(-179))),math.radians(179),.02)
        rates.append(heading.rate);angles.append(heading.yaw)
    assert abs(wrap(angles[-1]-math.radians(-179)))<.001
    assert max(abs(np.asarray(rates)))<=1.4
    assert max(abs(np.diff([0.]+rates)))/.02<=4.+1e-9
    assert max(abs(np.asarray(angles)-math.radians(179)))<math.radians(3)


def test_large_turn_is_bounded_and_stop_relinquishes_heading():
    h=TravelHeading();h.update((0.,0.),0.,.02);rates=[]
    for _ in range(300):h.update((-1.,0.),0.,.02);rates.append(h.rate)
    assert abs(wrap(h.yaw-math.pi))<.02
    assert max(abs(np.asarray(rates)))<=1.4
    assert max(abs(np.diff([0.]+rates)))/.02<=4.+1e-9
    h.update((0.,0.),1.2,.02)
    assert h.yaw==1.2 and h.rate==0.


def test_tight_corridor_heading_follows_route_without_changing_translation():
    velocity=(.2,.3)
    direction=corridor_direction(velocity,(0.,-.8),[(0.,-1.),(0.,0.),(0.,1.)])
    assert direction[0]==0. and direction[1]==pytest.approx(math.hypot(*velocity))
    assert velocity==(.2,.3)
    reverse=corridor_direction((-.1,-.3),(0.,.8),[(0.,1.),(0.,0.),(0.,-1.)])
    assert reverse[0]==0. and reverse[1]<0.
    assert corridor_direction((0.,0.),(0.,0.),[(0.,0.),(0.,1.)])==(0.,0.)
    assert corridor_direction(velocity,(0.,0.),[])==velocity
    # Sparse route corners must not point the body down the next segment early.
    direction=corridor_direction(velocity,(0.,-.3),[(0.,-2.),(0.,0.),(-2.,2.)])
    assert direction[0]==0. and direction[1]>0.


def test_speed_override_is_generated_separately_and_preserves_geometry(tmp_path):
    source=ROOT/'config/planner_robot.yaml';before=source.read_bytes()
    output=tmp_path/'planner.yaml';acceleration=configure(source,output,1.2)
    old,new=yaml.safe_load(before),yaml.safe_load(output.read_text())
    assert source.read_bytes()==before
    assert new['ref_speed']==1.2 and new['robot']['max_speed']==[1.2,1.2]
    assert acceleration==pytest.approx(1.68)
    for key in ['length','width','height','z_robot']:assert new['robot'][key]==old['robot'][key]
    assert new['adjust']==old['adjust']
    assert Path(new['pan']['dune_checkpoint']).is_file()


@pytest.mark.parametrize('speed',[float('nan'),float('inf'),0.,-1.,3.])
def test_invalid_speed_is_refused(tmp_path,speed):
    with pytest.raises(ValueError):configure(ROOT/'config/planner_robot.yaml',tmp_path/'planner.yaml',speed)
