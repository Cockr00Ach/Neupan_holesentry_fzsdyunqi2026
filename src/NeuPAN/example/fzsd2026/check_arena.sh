#!/usr/bin/env bash
# Full PGM arena, close-to-wall route, unmapped blocker, then physical blue patrols.
set -eo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=$(cd "$HERE/../../../.." && pwd)
OUT=${1:-/tmp/neupan_arena_acceptance}
mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
cd "$HERE"
cleanup() {
    mkdir -p "$OUT/last_run"
    cp /tmp/neupan_run/*.log "$OUT/last_run/" 2>/dev/null || true
    bash "$HERE/stop_sim.sh" > /dev/null 2>&1 || true
}
trap cleanup EXIT

bash run_sim.sh --world big_arena --gmap map/big_arena.yaml --wait --web --nav-only
python3 test_sim_arena.py --route coverage --min-clearance .25 --output "$OUT/coverage"
python3 test_sim_arena.py --route walls --min-clearance .25 --output "$OUT/walls"
python3 web/spawn_wall.py --x 0 --y 0 --length 1.2 --boxes 1 --height .8
python3 test_sim_arena.py --goals 15 0 -15 0 --box 0 0 1.2 .4 1.5708 --min-clearance .25 --output "$OUT/unmapped"
python3 web/spawn_wall.py --clear
cp /tmp/neupan_run/neupan_bridge.log "$OUT/static_bridge.log"

bash run_sim.sh --scene big_dynamic --headless --wait
python3 test_sim_arena.py --goals 15 0 -15 0 15 10 -15 -10 15 -10 -15 10 \
    --check-peers --min-clearance .25 --output "$OUT/dynamic"
cp /tmp/neupan_run/neupan_bridge.log "$OUT/dynamic_bridge.log"
cp /tmp/neupan_run/blue_bridge_*.log "$OUT/"
python3 plot_navigation_run.py "$OUT/coverage.csv" "$OUT/walls.csv" \
    "$OUT/unmapped.csv" "$OUT/dynamic.csv" --output "$OUT/trajectories.png"
echo "Acceptance traces and metrics: $OUT"
