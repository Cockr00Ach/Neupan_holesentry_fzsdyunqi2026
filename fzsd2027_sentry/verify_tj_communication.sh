#!/usr/bin/env bash
# Compile the external subscriber into this workspace; never build inside tj_vision.
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
TJ_SOURCE=${1:-/home/rm/Desktop/tj/tj_vision}
source "$SENTRY_ROOT/env.sh"
export ROS_DOMAIN_ID=46
export ROS_LOG_DIR="$SENTRY_ROOT/run/tj_communication/log"
mkdir -p "$ROS_LOG_DIR"
cmake -S "$SENTRY_ROOT/app/communication" -B "$SENTRY_ROOT/run/tj_external_build" \
    -DTJ_VISION_SOURCE_DIR="$TJ_SOURCE" -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$SENTRY_ROOT/run/tj_external_build" --target tj_subscribe_readonly -j2
exec /usr/bin/python3 "$SENTRY_ROOT/app/communication/test_ros_roundtrip.py" \
    --subscriber "$SENTRY_ROOT/run/tj_external_build/tj_subscribe_readonly" \
    --output "$SENTRY_ROOT/verification/tj_external/roundtrip"
