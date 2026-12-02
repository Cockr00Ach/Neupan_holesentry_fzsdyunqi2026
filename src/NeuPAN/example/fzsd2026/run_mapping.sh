#!/usr/bin/env bash
# Online mapping UI. --auto enables frontier exploration immediately.
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ARGS=()
for arg in "$@"; do
    if [ "$arg" = --auto ]; then ARGS+=(--auto-map); else ARGS+=("$arg"); fi
done
exec bash "$HERE/run_sim.sh" --world big_arena --mapping --nav-only "${ARGS[@]}"
