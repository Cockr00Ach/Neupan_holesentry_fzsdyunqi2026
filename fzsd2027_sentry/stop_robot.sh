#!/usr/bin/env bash
set -e
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$SENTRY_ROOT/env.sh"
exec python3 "$SENTRY_ROOT/runtime/run_robot.py" --stop

