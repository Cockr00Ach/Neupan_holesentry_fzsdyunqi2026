#!/usr/bin/env bash
# Source this file; never source another workspace's install directory.
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SENTRY_ROS_DISTRO=${ROS_DISTRO:-humble}
if [ ! -f "/opt/ros/$SENTRY_ROS_DISTRO/setup.bash" ]; then
    echo "Missing ROS 2: /opt/ros/$SENTRY_ROS_DISTRO/setup.bash" >&2
    return 1 2>/dev/null || exit 1
fi
source "/opt/ros/$SENTRY_ROS_DISTRO/setup.bash"
if [ -f "$SENTRY_ROOT/install/local_setup.bash" ]; then
    source "$SENTRY_ROOT/install/local_setup.bash"
fi
export SENTRY_ROOT
export PYTHONPATH="$SENTRY_ROOT:$SENTRY_ROOT/app${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1

