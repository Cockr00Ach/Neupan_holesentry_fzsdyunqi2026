"""Map-only endpoint evidence must never turn high 3D rays into free floor."""
import numpy as np

from mapping_evidence import endpoint_evidence, self_hit_mask


def test_ground_near_solid_edge_is_not_free_and_high_points_are_not_floor():
    data = np.array([[1.,0.,.03],[1.06,0.,.25],[2.,0.,1.5],[3.,0.,.02]])
    evidence = endpoint_evidence(data,footprint_radius=0.)
    free = evidence[evidence[:,3]==0]
    occupied = evidence[evidence[:,3]==1]
    np.testing.assert_allclose(free,[[3.,0.,.02,0.]])
    np.testing.assert_allclose(occupied,[[1.06,0.,.25,1.]])


def test_free_endpoint_behind_low_obstacle_does_not_generate_ray_samples():
    evidence = endpoint_evidence([[1.,0.,.2],[3.,0.,0.]],footprint_radius=0.)
    assert len(evidence)==2
    np.testing.assert_allclose(evidence[evidence[:,3]==0],[[3.,0.,0.,0.]])
    np.testing.assert_allclose(evidence[evidence[:,3]==1],[[1.,0.,.2,1.]])


def test_mapping_keeps_distinct_ground_hits_and_deduplicates_exact_xy_only():
    data = np.array([[2.,1.,.03],[2.01,1.01,.02],[3.,0.,.2],[3.01,.01,.3]])
    evidence = endpoint_evidence(np.repeat(data,20,axis=0),footprint_radius=0.)
    assert len(evidence)==3
    assert sorted(evidence[:,3])==[0.,0.,1.]
    np.testing.assert_allclose(evidence[evidence[:,3]==0,:2],data[:2,:2])


def test_ground_hits_in_one_body_voxel_reach_both_observed_world_cells():
    data=np.array([[2.01,0.,.01],[2.04,0.,.02]])
    assert len(np.unique(np.floor(data[:,:2]/.05),axis=0))==1
    evidence=endpoint_evidence(data,footprint_radius=0.)
    world=evidence[:,:2]+[.02,.017]
    cells=np.floor(world/.05).astype(int)
    np.testing.assert_array_equal(cells,[[40,0],[41,0]])
    # The mapper can fuse each world cell once without discarding either hit.
    assert len(np.unique(cells,axis=0))==2


def test_rotated_actual_footprint_covers_world_cell_centers_without_expanding_disk():
    evidence=endpoint_evidence(np.empty((0,3)),resolution=.05)
    body=evidence[:,:2]
    assert np.linalg.norm(body,axis=1).max()<=.200001
    yaw=np.pi/4
    c,s=np.cos(yaw),np.sin(yaw)
    for offset in ((0.,0.),(.012,.019),(4.94842091713,9.9567706945)):
        offset=np.asarray(offset)
        world=body@np.array([[c,s],[-s,c]])+offset
        cells=set(map(tuple,np.floor(world/.05).astype(int)))
        center=np.floor(offset/.05).astype(int)
        xx,yy=np.meshgrid(np.arange(center[0]-5,center[0]+6),
                         np.arange(center[1]-5,center[1]+6))
        possible=np.column_stack([xx.ravel(),yy.ravel()])
        inside=possible[np.linalg.norm((possible+.5)*.05-offset,axis=1)<=.2]
        assert all(tuple(cell) in cells for cell in inside)


def test_ground_guard_checks_all_original_solids_before_obstacle_voxel_reduction():
    # Both solids share a body voxel; only the second is within 10cm of ground.
    data=np.array([[1.06,0.,.25],[1.099,.049,.3],[1.19,.049,.02]])
    assert len(np.unique(np.floor(data[:2,:2]/.05),axis=0))==1
    evidence=endpoint_evidence(data,footprint_radius=0.)
    assert not np.any(evidence[:,3]==0.)
    assert np.count_nonzero(evidence[:,3]==1.)==1


def test_actual_footprint_evidence_is_bounded_to_inscribed_disk():
    evidence = endpoint_evidence(np.empty((0,3)))
    assert len(evidence)>10
    assert np.all(evidence[:,3]==0.)
    assert np.linalg.norm(evidence[:,:2],axis=1).max()<=.200001
    # Do not fabricate the one-metre disk needed to hide the sensor blind area.
    assert not np.any(np.linalg.norm(evidence[:,:2],axis=1)>.21)


def test_sensor_self_hits_invalid_and_out_of_range_points_are_excluded():
    data=np.array([[.1,.1,.4],[1.,0.,-.05],[13.,0.,0.],[np.nan,2.,.1]])
    assert endpoint_evidence(data,footprint_radius=0.).shape==(0,4)


def test_classification_keeps_the_input_scan_unchanged():
    data=np.array([[2.,0.,.03],[2.,1.,.5]])
    original=data.copy()
    evidence=endpoint_evidence(data,footprint_radius=0.)
    np.testing.assert_array_equal(data,original)
    assert evidence.dtype==np.float32


def test_rotated_chassis_self_filter_keeps_external_returns_and_rejects_self():
    from shapely.geometry import Point,box
    from shapely import affinity
    data=np.array([[.34,.29,.4],[.38,0.,.4],[-.34,-.29,.4],[0.,0.,.8]])
    classified=self_hit_mask(data,.35,.30,.65)
    for yaw in (0.,np.pi/4,np.pi/2,-np.pi/3):
        c,s=np.cos(yaw),np.sin(yaw)
        world=data[:,:2]@np.array([[c,s],[-s,c]])
        shape=affinity.rotate(box(-.35,-.30,.35,.30),yaw,use_radians=True)
        expected=[shape.covers(Point(p)) and z<=.65 for p,z in zip(world,data[:,2])]
        np.testing.assert_array_equal(classified,expected)
    np.testing.assert_array_equal(classified,[True,False,True,False])
