#!/usr/bin/env bash
set -e
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export IGN_PARTITION=${IGN_PARTITION:-fzsd2027_sentry_sim}
export GZ_PARTITION=${GZ_PARTITION:-$IGN_PARTITION}
source "$SENTRY_ROOT/env.sh"
python3 "$SENTRY_ROOT/runtime/doctor.py" --simulation > /dev/null
export NEUPAN_LOG_DIR=${NEUPAN_LOG_DIR:-$SENTRY_ROOT/run/sim/logs}
exec bash "$SENTRY_ROOT/app/run_mapping.sh" "$@"

