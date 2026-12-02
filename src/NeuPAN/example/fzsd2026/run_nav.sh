#!/usr/bin/env bash
# Navigation UI with a PGM map. --map accepts its YAML metadata file.
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
MAP="$HERE/map/big_arena.yaml"
ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --map) MAP="$2"; shift 2 ;;
        --dynamic) ARGS+=(--explore); shift ;;
        *) ARGS+=("$1"); shift ;;
    esac
done
exec bash "$HERE/run_sim.sh" --world big_arena --gmap "$MAP" --wait --web --nav-only "${ARGS[@]}"
