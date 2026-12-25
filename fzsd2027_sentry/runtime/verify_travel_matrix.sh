#!/usr/bin/env bash
# Actual Gazebo tests. No driver, serial bridge or physical robot is started.
set -eo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"
source env.sh
export ROS_DOMAIN_ID=42 IGN_PARTITION=fzsd2027_travel_20261211 GZ_PARTITION=fzsd2027_travel_20261211
OUT=${SENTRY_TRAVEL_OUT:-"$ROOT/run/validation/travel_$(date +%Y%m%dT%H%M%S)"}
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
export GZ_WORLD_YAML="$OUT/world.yaml"
cat > "$GZ_WORLD_YAML" <<'YAML'
world: perception_test
robots:
  perception_test:
  - {name: red_standard_robot1, color: red, x_pose: '2.5', y_pose: '-2.6', z_pose: '0.10', yaw: '0.3'}
YAML
python3 runtime/generate_perception_map.py --out "$OUT/startup_fixture" > "$OUT/fixture_generation.log"
trap './stop_sim.sh > "$OUT/stop.log" 2>&1' EXIT
failed=0
run_case() {
    local name="$1" scenario="$2" speed="$3" gap="$4" heading="$5" bypass="$6"
    local dest="$OUT/$name"
    mkdir -p "$dest"
    ./stop_sim.sh > "$dest/stop_previous.log" 2>&1
    local flags=() checks=()
    if [ "$heading" = yes ]; then flags+=(--follow-travel); fi
    if [ "$bypass" = yes ]; then checks+=(--expect-bypass); fi
    if ./run_nav.sh --field --speed "$speed" "${flags[@]}" --world perception_test --map "$OUT/startup_fixture.yaml" --headless > "$dest/launch.log" 2>&1; then
        if python3 runtime/verify_travel_simulation.py --scenario "$scenario" --gap "$gap" "${checks[@]}" --out "$dest" > "$dest/test.log" 2>&1; then
            echo "$name PASS"
        else
            echo "$name FAIL (see $dest/test.log)"; failed=1
        fi
        cp run/sim/logs/neupan_bridge.log "$dest/bridge.log"
        cp run/sim/logs/gimbal_reference.log "$dest/heading.log"
    else
        echo "$name LAUNCH FAILED"; failed=1
    fi
}
cases=("$@")
if [ ${#cases[@]} -eq 0 ]; then
    cases=(corridor_070 corridor_080 corridor_055_bypass general unknown straight baseline repeat)
fi
for case_name in "${cases[@]}"; do
    case "$case_name" in
        corridor_070) run_case "$case_name" corridor 1.2 .70 yes no ;;
        corridor_080) run_case "$case_name" corridor 1.2 .80 yes no ;;
        corridor_055_bypass) run_case "$case_name" corridor 1.2 .55 yes yes ;;
        general|repeat) run_case "$case_name" general 1.2 .80 yes no ;;
        unknown) run_case "$case_name" unknown 1.2 .80 yes no ;;
        straight) run_case "$case_name" straight 1.2 .80 yes no ;;
        baseline) run_case "$case_name" general .6 .80 no no ;;
        *) echo "Unknown case: $case_name" >&2; exit 2 ;;
    esac
done
python3 - "$OUT" "$failed" <<'PY'
import json,sys
from pathlib import Path
out=Path(sys.argv[1]);reports={p.parent.name:json.loads(p.read_text()) for p in out.glob('*/report.json')}
result={'passed':sys.argv[2]=='0' and bool(reports) and all(r['passed'] for r in reports.values()),
        'physical_hardware_tested':False,'cases':reports}
(out/'matrix.json').write_text(json.dumps(result,indent=2)+'\n')
PY
exit "$failed"
