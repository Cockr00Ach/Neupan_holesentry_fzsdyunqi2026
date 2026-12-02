"""Counterexamples for the experimental RMUC terrain endpoint classifier."""
import numpy as np
from scipy.spatial.transform import Rotation

from terrain_evidence import classify_terrain, quaternion_matrix


def surface(height):
    x,y = np.meshgrid(np.arange(.60,5.81,.05),np.arange(-1.2,1.21,.05))
    return np.column_stack([x.ravel(),y.ravel(),height(x).ravel()])


def classify_world(points, pitch=0., position=None):
    quaternion = Rotation.from_euler('y',pitch,degrees=True).as_quat()
    rotation = quaternion_matrix(quaternion)
    if position is None:
        position = np.array([0.,0.,.2])+rotation@np.array([0.,0.,.076])
    raw = (points-position)@rotation-np.array([0.,0.,.43])
    return classify_terrain(raw,position,quaternion),raw


def test_full_se3_keeps_a_tilted_flat_support_surface_in_world_coordinates():
    rotation = Rotation.from_euler('y',-10.,degrees=True).as_matrix()
    tangent = surface(lambda x:np.zeros_like(x))
    world = tangent@rotation.T+np.array([0.,0.,.2])
    result,_ = classify_world(world,pitch=-10.)
    np.testing.assert_allclose(result.world_points,world,atol=1e-12)
    assert len(result.ground)>.98*len(world)
    assert not len(result.obstacle)


def test_observed_ten_degree_ramp_reaches_the_high_platform_without_widening_height_band():
    slope = np.tan(np.radians(10.))
    world = surface(lambda x:.2+np.clip((x-2.)*slope,0.,.4))
    result,raw = classify_world(world)
    assert len(result.ground)>.95*len(world)
    assert np.any(result.ground[:,2]>.59)
    # The old scalar-height gate marks the same real ramp as obstacles.
    assert np.count_nonzero(.506+raw[:,2]>=.10)>.5*len(world)


def test_equally_high_vertical_step_does_not_become_connected_ground():
    world = surface(lambda x:np.where(x<2.,.2,.6))
    result,_ = classify_world(world)
    assert not np.any(result.ground[:,2]>.3)
    assert np.any(result.obstacle[:,2]>.59)


def test_missing_ramp_observations_do_not_create_a_route_to_an_isolated_platform():
    world = surface(lambda x:np.where(x<2.,.2,.6))
    world = world[(world[:,0]<1.8)|(world[:,0]>4.3)]
    result,_ = classify_world(world)
    assert not np.any(result.ground[:,2]>.3)


def test_a_steep_nineteen_degree_surface_is_not_accepted_by_accumulating_noise_tolerance():
    slope = np.tan(np.radians(19.))
    world = surface(lambda x:.2+np.clip((x-2.)*slope,0.,.4))
    result,_ = classify_world(world)
    assert not np.any(result.ground[:,2]>.55)


def test_a_wall_column_is_not_erased_by_coplanar_floor_returns():
    floor = surface(lambda x:np.full_like(x,.2))
    y,z = np.meshgrid(np.arange(-1.2,1.21,.05),np.arange(.2,1.21,.04))
    wall = np.column_stack([np.full(y.size,2.025),y.ravel(),z.ravel()])
    result,_ = classify_world(np.vstack([floor,wall]))
    assert result.vertical_cells.any()
    assert not np.any((result.ground[:,0]>=2.)&(result.ground[:,0]<2.1))
    assert np.count_nonzero(np.isclose(result.obstacle[:,0],2.025))>=len(wall)*.98


def test_drop_returns_are_not_free_ground_and_no_unobserved_strip_is_fabricated():
    world = surface(lambda x:np.where(x<2.,.2,-.2))
    result,_ = classify_world(world)
    assert not np.any(result.ground[:,2]<.1)
    assert len(result.negative)>0
    # Output is a subset of measured endpoints; no floor fill or projected ray.
    observed = {tuple(np.round(p,10)) for p in result.world_points}
    assert all(tuple(np.round(p,10)) in observed for p in result.ground)


def test_a_continuously_observed_down_ramp_remains_distinct_from_a_drop():
    slope = np.tan(np.radians(10.))
    world = surface(lambda x:.2-np.clip((x-2.)*slope,0.,.4))
    result,_ = classify_world(world)
    assert len(result.ground)>.95*len(world)
    assert np.any(result.ground[:,2]<-.19)
