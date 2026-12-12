#!/usr/bin/env bash
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$SENTRY_ROOT/env.sh"
# Python regressions check this checkout, even before rebuilding the hardware
# package. Hardware integration tests separately exercise the installed nodes.
export PYTHONPATH="$SENTRY_ROOT/src/fzsd_sentry_hardware:$PYTHONPATH"
python3 "$SENTRY_ROOT/runtime/doctor.py" --simulation --output "$SENTRY_ROOT/verification/environment.json"
cd "$SENTRY_ROOT/app"
python3 -m pytest -q test_global_guidance.py test_global_unknown_policy.py test_live_global_map.py test_omni_cartesian.py \
    test_map_builder.py test_near_map_confirmation.py test_autonomous_mapper.py test_bridge_handoff.py \
    test_bridge_local_guard.py test_live_obstacle_guard.py test_exploration_freshness.py \
    test_exploration_frontiers.py test_exploration_handoff.py test_exploration_routing.py \
    test_exploration_line_checks.py test_mapping_evidence.py test_scan_pose.py test_scan_pose3d.py \
    test_real_vehicle_cloud.py test_self_filter_review.py test_obstacle_recognition_review.py test_terrain_ground.py \
    test_web_scene.py test_web_initial_pose.py \
    test_gimbal_navigation.py test_final_body_envelope.py test_mid360_quality.py test_stream_integrity.py test_field_simulation.py test_pointcloud_scheduling.py \
    test_mecanum_integral.py test_rviz_resources.py test_startup_ui.py communication/test_velocity_preview.py \
    test_travel_heading.py test_tracking_diagnostics.py test_approach.py test_corridor.py test_stationary_imu_init.py test_robot_marker_tf.py test_control_feedback.py

