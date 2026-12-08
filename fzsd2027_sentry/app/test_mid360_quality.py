"""Near-body noise filtering must preserve reliable nearby hazards."""
from pathlib import Path
from types import SimpleNamespace as NS
import subprocess

import numpy as np
import pytest

from lidar_geometry import mid360_quality_mask, fixed_mount
from fzsd_sentry_hardware.geometry import decode_mid360_tags, remove_self_returns

ROOT = Path(__file__).resolve().parents[1]


def test_near_noise_is_filtered_without_a_blind_distance_crop():
    tags = np.array([0, 0x40, 0x10, 0x01, 0x04, 0x20, 0x08, 0x02, 0x10, 0x20])
    points = np.zeros((len(tags), 3)); points[:, 0] = [.3]*8+[2., 2.]
    np.testing.assert_array_equal(mid360_quality_mask(points, tags, .75),
        [True, True, False, False, False, False, False, False, True, False])


def test_reliable_wall_and_sparse_pole_just_outside_user_envelope_survive():
    mount = fixed_mount(ROOT/'config/mid360_gimbal_calibrated.urdf',
                        'gimbal_navigation_base', 'front_mid360')
    body = np.array([[0., .301, .12], [.301, 0., .35], [0., -.301, .2], [0., .4, .15]])
    raw = (body-mount[:3, 3])@mount[:3, :3]
    accepted = mid360_quality_mask(raw, [0, 0x40, 0, 0x20])
    filtered, removed = remove_self_returns(raw[accepted], mount,
        [-.3, -.3, -.02, .3, .3, .554], 0.)
    assert removed == 0
    np.testing.assert_allclose(filtered, raw[:3])


def test_measured_near_body_residuals_are_quality_noise_not_the_ground_plane():
    with np.load(ROOT/'verification/2026-12-09/near_body_residual/traced_near_collisions.npz') as data:
        points = data['points']
    mount = fixed_mount(ROOT/'config/mid360_gimbal_calibrated.urdf',
                        'gimbal_navigation_base', 'front_mid360')
    raw = (points[:, :3]-mount[:3, 3])@mount[:3, :3]
    accepted = mid360_quality_mask(raw, points[:, 4].astype('u1'))
    assert len(points) == 716 and np.count_nonzero(~accepted) == 685
    assert np.min(points[:, 7]) > .08  # independent raw-IMU floor, not the tested LIO plane
    assert np.all((points[accepted, 4].astype('u1') & 0x3f) == 0)


def test_tag_decoder_respects_row_padding_and_field_metadata():
    data = bytearray(88)
    for offset, tag in zip([16, 36, 60, 80], [0, 16, 32, 64]):
        data[offset] = tag
    field = NS(name='tag', offset=16, datatype=2, count=1)
    msg = NS(fields=[field], width=2, height=2, point_step=20, row_step=44, data=data)
    np.testing.assert_array_equal(decode_mid360_tags(msg), [0, 16, 32, 64])
    msg.data = data[:-5]
    with pytest.raises(ValueError, match='layout'):
        decode_mid360_tags(msg)
    msg.data = data; field.datatype = 7
    with pytest.raises(ValueError, match='uint8'):
        decode_mid360_tags(msg)


def test_native_lio_and_navigation_quality_decisions_match_for_every_tag(tmp_path):
    header = ROOT/'src/hardware/point_lio/include/mid360_quality.hpp'
    source = tmp_path/'quality.cpp'; executable = tmp_path/'quality'
    source.write_text('#include <iostream>\n#include "'+str(header)+'"\n'
        'int main(){for(double r:{.2,.75,.76,2.})for(int t=0;t<256;++t)'
        'std::cout<<accept_mid360_quality(t,r*r,.75*.75)<<" ";}\n')
    subprocess.run(['g++', '-std=c++17', str(source), '-o', str(executable)],
                   check=True, capture_output=True)
    actual = np.fromstring(subprocess.check_output([str(executable)], text=True), sep=' ', dtype=int)
    expected = np.concatenate([mid360_quality_mask(np.c_[np.full(256,r),np.zeros((256,2))],
        np.arange(256,dtype='u1'),.75) for r in [.2,.75,.76,2.]])
    np.testing.assert_array_equal(actual, expected)
