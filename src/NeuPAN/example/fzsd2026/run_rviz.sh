#!/usr/bin/env bash
# The resource overlay applies only to this RViz process; system ROS is untouched.
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if ! command -v rviz2 >/dev/null 2>&1 || [ -z "${AMENT_PREFIX_PATH:-}" ]; then
    source /opt/ros/humble/setup.bash
fi
exec python3 "$HERE/rviz_resources.py" "$@"
