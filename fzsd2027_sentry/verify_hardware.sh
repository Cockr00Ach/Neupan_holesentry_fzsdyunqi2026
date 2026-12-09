#!/usr/bin/env bash
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$SENTRY_ROOT/env.sh"
cd "$SENTRY_ROOT"
python3 runtime/doctor.py --hardware --output verification/hardware_environment.json
python3 -m pytest -q src/fzsd_sentry_hardware/test app/communication/test_velocity_preview.py app/test_real_vehicle_cloud.py
ROS_DOMAIN_ID=44 python3 runtime/verify_sensor_adapter.py
ROS_DOMAIN_ID=68 python3 runtime/verify_gimbal_adapter.py
ROS_DOMAIN_ID=45 python3 runtime/verify_mid360_pipeline.py
ROS_DOMAIN_ID=72 python3 runtime/verify_lio_stream_fault.py
cmake -S app/communication -B run/tj_communication_build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build run/tj_communication_build --target tj_subscribe_readonly -j2
ROS_DOMAIN_ID=46 python3 app/communication/test_ros_roundtrip.py \
  --subscriber run/tj_communication_build/tj_subscribe_readonly --output verification/tj_communication
ROS_DOMAIN_ID=48 python3 runtime/verify_twist_output.py
