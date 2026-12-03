#!/usr/bin/env bash
set -eo pipefail
# Use the system compiler/interpreter with Humble's native extensions.
export PATH="/usr/bin:$PATH"
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
MODE=${1:---simulation}
case "$MODE" in
    --simulation) TARGET=rmu_gazebo_simulator ;;
    --robot|--hardware) TARGET=fzsd_sentry_hardware ;;
    --interfaces-only) TARGETS=(rmoss_interfaces fzsd_rm_interfaces vision_interfaces) ;;
    *) echo "Usage: ./setup.sh [--simulation|--robot|--hardware|--interfaces-only]"; exit 2 ;;
esac
if [ "$MODE" != --interfaces-only ]; then TARGETS=("$TARGET"); fi
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
python3 "$SENTRY_ROOT/runtime/doctor.py" --python-only
command -v colcon >/dev/null || { echo 'Install python3-colcon-common-extensions first'; exit 1; }
cd "$SENTRY_ROOT"
python3 "$SENTRY_ROOT/runtime/prepare_build.py"
# Build native code on the target computer; do not copy x86 install/ to ARM.
# local_setup at runtime avoids any generated parent-workspace chain.
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --base-paths "$SENTRY_ROOT/src" --packages-up-to "${TARGETS[@]}" \
    --parallel-workers "${SENTRY_BUILD_WORKERS:-2}" \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
source "$SENTRY_ROOT/env.sh"
case "$MODE" in
  --simulation) CHECK_ARGS=(--simulation) ;;
  --robot|--hardware) CHECK_ARGS=(--hardware) ;;
  *) CHECK_ARGS=() ;;
esac
python3 "$SENTRY_ROOT/runtime/doctor.py" "${CHECK_ARGS[@]}"

