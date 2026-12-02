#!/usr/bin/env bash
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
exec bash "$SENTRY_ROOT/stop_sim.sh" "$@"
