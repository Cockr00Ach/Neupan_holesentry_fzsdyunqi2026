#!/usr/bin/env bash
# tj_vision owns its camera and serial port. Start its aaa_yq/aaa_fzsd separately.
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
echo "tj_vision navigation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID, geometry_msgs/msg/Twist -> /red_standard_robot1/cmd_vel" >&2
# The existing runner preserves dry-run isolation and all command/sensor watchdogs.
exec bash "$SENTRY_ROOT/run_robot.sh" "$@" --cmd-topic /red_standard_robot1/cmd_vel
