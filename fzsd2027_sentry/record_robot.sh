#!/usr/bin/env bash
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$SENTRY_ROOT/env.sh"
exec python3 "$SENTRY_ROOT/runtime/record_robot.py" "$@"
