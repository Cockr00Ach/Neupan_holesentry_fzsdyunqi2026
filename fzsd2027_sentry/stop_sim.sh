#!/usr/bin/env bash
set -e
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export IGN_PARTITION=${IGN_PARTITION:-fzsd2027_sentry_sim}
export GZ_PARTITION=${GZ_PARTITION:-$IGN_PARTITION}
source "$SENTRY_ROOT/env.sh"
if [ "$(python3 -c 'import sys;sys.path.insert(0,sys.argv[1]);from runtime.processes import living;print(len(living("sim")))' "$SENTRY_ROOT")" != 0 ]; then
    python3 "$SENTRY_ROOT/runtime/send_stop.py" || true
fi
python3 "$SENTRY_ROOT/runtime/processes.py" stop --kind sim

