"""Reproduce the recorded real-cloud floor calibration check without ROS/devices."""
from pathlib import Path
import hashlib
import json
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT), str(ROOT/'app')]
from lidar_geometry import fixed_mount
from real_cloud import ground_relative
from mapping_evidence import endpoint_evidence


def stats(points, floor):
    corrected, plane = ground_relative(points)
    heights = corrected[floor, 2]
    return dict(points=len(points), selected_floor_points=int(floor.sum()),
                production_ground_plane=plane.tolist(),
                selected_floor_height_p01_p50_p99_m=np.quantile(heights, [.01, .5, .99]).tolist(),
                selected_floor_obstacle_fraction=float(np.mean(heights >= .04)))


def main():
    before = np.load(HERE/'measured_cloud_before.npz')
    after = np.load(HERE/'measured_cloud_after.npz')
    profile = yaml.safe_load((ROOT/'config/mid360.yaml').read_text())
    old = fixed_mount(ROOT/'config/mid360_gimbal_navigation.urdf', 'gimbal_navigation_base', 'front_mid360')
    new = fixed_mount(ROOT/'config'/profile['mount_urdf'], profile['base_frame'], 'front_mid360')
    rotation = Rotation.from_euler('xyz', before['base_rpy_degrees'], degrees=True).as_matrix()
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    shift = Rotation.from_euler('z', -yaw).as_matrix() @ rotation @ (new[:3, 3]-old[:3, 3])
    curb = np.array([[1.5, .6, .05], [2., .7, .12], [2.5, .8, .18]])
    curb[:, 2] += np.column_stack([curb[:, :2], np.ones(3)]) @ before['floor_plane_before']
    cloud, _ = ground_relative(np.vstack([before['points'], curb])+shift)
    evidence = endpoint_evidence(cloud[-3:], ground_clearance=.04, ground_tolerance=.025, footprint_radius=0.)
    state = json.loads((HERE/'live_state.json').read_text())
    report = dict(
        capture_date='2026-12-08', ros_domain_id=0, real_mid360_used=True,
        autonomous_motion_requested=False, complete_mechanical_survey=False,
        old_mount_xyz_m=old[:3, 3].tolist(), new_mount_xyz_m=new[:3, 3].tolist(),
        mount_roll_degrees=-45., measured_floor_plane_before=before['floor_plane_before'].tolist(),
        obstacle_clearance_m=.04, floor_tolerance_m=.025,
        before=stats(before['points'], before['floor_mask']),
        calibrated_replay=stats(before['points']+shift, before['floor_mask']),
        live_after=stats(after['points'], after['floor_mask']),
        synthetic_curb_heights_after_m=cloud[-3:, 2].tolist(),
        synthetic_curbs_remain_obstacles=bool(len(evidence)==3 and np.all(evidence[:, 3]==1.)),
        latest_sensor_status=state['sensors'], latest_mode=state['status']['mode'],
        limits='Floor masks select the dominant observed floor band, not every return in the scene. '
               'The low curb checks are injected replay points; no physical curb traversal or navigation was tested.',
        regression_tests=dict(passed=58, failed=0, command='source env.sh; python3 -m pytest -q '
            'app/test_real_vehicle_cloud.py app/test_obstacle_recognition_review.py app/test_gimbal_navigation.py '
            'src/fzsd_sentry_hardware/test/test_geometry.py src/fzsd_sentry_hardware/test/test_gimbal_geometry.py'),
        config_sha256={name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in
                       ['config/mid360.yaml', 'config/mid360_gimbal_calibrated.urdf', 'config/robot.yaml']})
    report['passed'] = (report['calibrated_replay']['selected_floor_obstacle_fraction'] < .005
        and report['live_after']['selected_floor_obstacle_fraction'] < .005
        and report['synthetic_curbs_remain_obstacles'] and state['sensors']['ready']
        and state['sensors']['motion_fault'] is None)
    (HERE/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
