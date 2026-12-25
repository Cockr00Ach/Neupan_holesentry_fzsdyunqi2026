#!/bin/bash
# One-command bring-up for the NeuPAN fzsd2026 sentry simulation.
#
#   ./run_sim.sh                      # headless Gazebo + robots + NeuPAN bridge
#   ./run_sim.sh --rviz               # ... and RViz for visualization
#   ./run_sim.sh --goal 6 -6 0        # drive to a specific goal at start-up
#   ./run_sim.sh --gui                # also open the Gazebo GUI (viewer only)
#   ./run_sim.sh --wait               # do not follow planner.yaml, wait for /goal_pose
#   ./run_sim.sh --web                # also serve the web view on 127.0.0.1:8088
#   ./run_sim.sh --webpage            # also open the ready mapping/navigation page
#   ./run_sim.sh --slam               # also build a 2D SLAM map (/neupan_map)
#   ./run_sim.sh --gmap map/rmul_2025_slam.yaml   # plan globally on a saved map
#   ./run_sim.sh --nav-only           # spawn the robots without the 1080p camera
#                                     (real-time factor ~1.0 instead of ~0.7)
#   ./run_sim.sh --field              # calibrated left MID360, real body/FOV and 0.6m/s profile
#   ./run_sim.sh --field --follow-travel --speed 1.2  # simulation travel heading and speed
#   ./run_sim.sh --lidar-config ../config/sim_lidar.yaml  # coupled real mounting/FOV
#   ./run_sim.sh --scene big_dynamic  # PGM guidance + two physical blue patrol robots
#
# Notes
#  * Gazebo runs in server-only mode (-s): with the GUI attached the Sensors system
#    of this Gazebo 6 build does not publish the lidar/camera topics.
#  * The chassis is driven through <robot_ns>/robot_base/chassis_cmd; nothing else
#    (nav2, the referee) is started by this script.
set +u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export IGN_PARTITION=${IGN_PARTITION:-fzsd2027_sentry_sim}
export GZ_PARTITION=${GZ_PARTITION:-$IGN_PARTITION}

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=$(cd "$HERE/.." && pwd)

LIDAR_CONFIG=${SENTRY_SIM_LIDAR_CONFIG:-$WS/config/sim_lidar.yaml}
BRIDGE_CONFIG="$HERE/bridge_params.yaml"
FIELD_SIM=0
FOLLOW_TRAVEL=0
SIM_SPEED=""
WORLD=rmul_2025
ROBOT=red_standard_robot1
GOAL=""
START_RVIZ=0
START_GUI=0
START_BRIDGE=1
START_REFEREE=0
WAIT_FOR_GOAL=0
START_WEB=0
OPEN_WEBPAGE=0
START_SLAM=0
FAST_NAV=0
MAPPING_MODE=0
AUTO_MAP=0
WEB_PORT=8088
NAV_ONLY=0
GLOBAL_MAP=""
PLANNER_CONFIG=""
START_EXPLORE=0
EXPLORE_ROBOTS="blue_standard_robot1 blue_standard_robot2"
EXPLORE_SPLIT=0          # 1: blue1 south half, blue2 north half
EXPLORE_MODE=bridge      # bridge: blue NeuPAN bridge + goal feeder; patrol: kinematic

# One-command test profiles.  Everything else can still be overridden after the
# scene arguments, e.g. ./run_sim.sh --scene big_dynamic --no-bridge.
if [ "${1:-}" = "--scene" ] && [ -n "${2:-}" ]; then
    case "$2" in
        big_dynamic)
            WORLD=big_arena
            GOAL="10 0 0"
            GLOBAL_MAP="$HERE/map/big_arena.yaml"
            START_EXPLORE=1
            EXPLORE_ROBOTS="blue_standard_robot1 blue_standard_robot2"
            EXPLORE_SPLIT=1
            EXPLORE_MODE=bridge
            START_WEB=1
            START_GUI=1
            NAV_ONLY=1
            ;;
        rmul_dynamic)
            WORLD=rmul_2025
            GOAL="5 0 0"
            START_EXPLORE=1
            EXPLORE_ROBOTS="blue_standard_robot1"
            START_WEB=1
            START_GUI=1
            NAV_ONLY=1
            ;;
        *)
            echo "unknown scene: $2 (use big_dynamic or rmul_dynamic)" >&2
            exit 2
            ;;
    esac
    shift 2
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --field) FIELD_SIM=1; LIDAR_CONFIG="$WS/config/sim_mid360_field.yaml"; BRIDGE_CONFIG="$WS/config/robot.yaml"; shift ;;
        --follow-travel) FOLLOW_TRAVEL=1; shift ;;
        --speed)
            if [ $# -lt 2 ]; then echo '--speed requires a value in m/s' >&2; exit 2; fi
            SIM_SPEED="$2"; shift 2 ;;
        --bridge-config) BRIDGE_CONFIG="$2"; shift 2 ;;
        --lidar-config) LIDAR_CONFIG="$2"; shift 2 ;;
        --world) WORLD="$2"; shift 2 ;;
        --robot) ROBOT="$2"; shift 2 ;;
        --goal) GOAL="$2 $3 $4"; shift 4 ;;
        --rviz) START_RVIZ=1; shift ;;
        --gui) START_GUI=1; shift ;;
        --headless) START_GUI=0; shift ;;
        --fast) FAST_NAV=1; shift ;;
        --referee) START_REFEREE=1; shift ;;
        --wait) WAIT_FOR_GOAL=1; GOAL=""; shift ;;
        --web) START_WEB=1; shift ;;
        --webpage) START_WEB=1; OPEN_WEBPAGE=1; shift ;;
        --slam) START_SLAM=1; shift ;;
        --mapping) MAPPING_MODE=1; START_SLAM=1; START_WEB=1; WAIT_FOR_GOAL=1; GOAL=""; shift ;;
        --auto-map) MAPPING_MODE=1; AUTO_MAP=1; START_SLAM=1; START_WEB=1; WAIT_FOR_GOAL=1; GOAL=""; shift ;;
        --gmap) GLOBAL_MAP=$2; shift 2 ;;
        --nav-only) NAV_ONLY=1; shift ;;
        --planner-config) PLANNER_CONFIG=$2; shift 2 ;;
        --web-port) WEB_PORT=$2; shift 2 ;;
        --explore) START_EXPLORE=1; shift ;;
        --explore-robots) EXPLORE_ROBOTS="$2"; shift 2 ;;
        --explore-mode) EXPLORE_MODE="$2"; shift 2 ;;
        --no-bridge) START_BRIDGE=0; shift ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

if [ "$MAPPING_MODE" = 1 ] && [ -n "$GLOBAL_MAP" ]; then
    echo "mapping builds an online map; use run_nav.sh to navigate with an existing PGM" >&2
    exit 2
fi
if [ "$MAPPING_MODE" = 1 ]; then
    START_EXPLORE=0
    if [ "$FIELD_SIM" = 0 ]; then PLANNER_CONFIG="$HERE/mapping_planner.yaml"; fi
fi

if [ -n "$SIM_SPEED" ]; then
    if [ "$FIELD_SIM" != 1 ] || [ "$FAST_NAV" = 1 ]; then
        echo '--speed requires --field and cannot be combined with --fast' >&2; exit 2
    fi
    python3 -c 'import math,sys;v=float(sys.argv[1]);assert math.isfinite(v) and .1<=v<=2.5,"--speed must be .1..2.5 m/s"' "$SIM_SPEED" || exit 2
fi

source /opt/ros/humble/setup.bash
if [ -f "$WS/install/local_setup.bash" ]; then
    source "$WS/install/local_setup.bash"
else
    echo "error: $WS/install/local_setup.bash not found - build the workspace first" >&2
    exit 1
fi

# Select the robot list from gz_world.yaml for this world (spawn_robots.launch.py
# reads this environment variable at generation time).
export GZ_WORLD_NAME="$WORLD"
if [ "$MAPPING_MODE" = 1 ] || [ "$FIELD_SIM" = 1 ]; then
    export NEUPAN_SPAWN_ROBOTS="$ROBOT"
fi

# The planner.yaml start-up waypoints belong to the RMUL field; in another world
# wait for a /goal_pose (web click) unless the caller passed --goal.
if [ "$WORLD" != "rmul_2025" ] && [ -z "$GOAL" ]; then
    WAIT_FOR_GOAL=1
fi

SIM_RES=$(ros2 pkg prefix rmu_gazebo_simulator)/share/rmu_gazebo_simulator/resource
ROBOT_MODELS=$(ros2 pkg prefix fzsd2026_robot_description)/share/fzsd2026_robot_description/resource/models
export IGN_GAZEBO_RESOURCE_PATH="$SIM_RES/models:$ROBOT_MODELS:${IGN_GAZEBO_RESOURCE_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$SIM_RES/models:$ROBOT_MODELS:${GZ_SIM_RESOURCE_PATH:-}"

WORLD_SDF="$SIM_RES/worlds/${WORLD}_world.sdf"
if [ ! -f "$WORLD_SDF" ]; then
    echo "error: world file not found: $WORLD_SDF" >&2
    exit 1
fi

LOG_DIR=${NEUPAN_LOG_DIR:-$WS/run/sim/logs}
mkdir -p "$LOG_DIR"
echo "logs: $LOG_DIR"

# ---------------------------------------------------------------- owned processes
# Stop only services recorded by this project, never by a global name match.
bash "$WS/stop_sim.sh"
record_pid() {
    python3 "$WS/runtime/processes.py" record --kind sim --pid "$1"
}

LIDAR_PARAMS=()
SIM_GIMBAL=0
LEGACY_LIDAR_HEIGHT_ARGS=()
if [ "$LIDAR_CONFIG" != legacy ]; then
    export SENTRY_SIM_LIDAR_CONFIG=$(realpath "$LIDAR_CONFIG")
    python3 "$WS/runtime/sim_lidar.py" "$SENTRY_SIM_LIDAR_CONFIG" --output "$LOG_DIR/lidar_params.yaml" || exit 2
    LIDAR_PARAMS=(--params-file "$LOG_DIR/lidar_params.yaml")
    SIM_GIMBAL=$(python3 -c "import yaml,sys;print(int(yaml.safe_load(open(sys.argv[1])).get('reference_mode')=='gimbal'))" "$SENTRY_SIM_LIDAR_CONFIG")
    if [ "$SIM_GIMBAL" = 1 ] && [ "$START_EXPLORE" = 1 ]; then
        echo 'Gimbal reference currently supports one navigation robot; disable peer exploration.' >&2
        exit 2
    fi
else
    unset SENTRY_SIM_LIDAR_CONFIG
    LEGACY_LIDAR_HEIGHT_ARGS=(-p lidar_height:=0.506)
fi

if [ "$FOLLOW_TRAVEL" = 1 ] && [ "$SIM_GIMBAL" != 1 ]; then
    echo '--follow-travel requires a gimbal-mounted simulation profile (--field)' >&2; exit 2
fi
if [ -n "$SIM_SPEED" ]; then
    SPEED_SOURCE=${PLANNER_CONFIG:-$WS/config/planner_robot.yaml}
    PLANNER_CONFIG="$LOG_DIR/planner_speed.yaml"
    SIM_ACCEL=$(python3 "$WS/runtime/sim_speed.py" "$SPEED_SOURCE" --output "$PLANNER_CONFIG" --speed "$SIM_SPEED") || exit 2
fi

# ---------------------------------------------------------------- gazebo
echo "[1/4] starting Gazebo ($WORLD, headless server)"
nohup ign gazebo -v 2 -r -s "$WORLD_SDF" > "$LOG_DIR/gazebo.log" 2>&1 &
record_pid "$!"
GAZEBO_PID=$!
for _ in $(seq 1 30); do
    if timeout 3 ign service -l 2>/dev/null | grep -q "world/default"; then break; fi
    sleep 1
done

if [ "$START_GUI" = 1 ]; then
    echo "      starting the Gazebo GUI viewer"
    nohup ign gazebo -g > "$LOG_DIR/gazebo_gui.log" 2>&1 &
    record_pid "$!"
fi

# ---------------------------------------------------------------- robots
echo "[2/4] spawning robots"
if [ "$NAV_ONLY" = 1 ]; then
    export GAZEBO_DISABLE_CAMERA=1
    echo "      nav-only: robots spawned without the 1080p camera"
fi
nohup ros2 launch rmu_gazebo_simulator spawn_robots.launch.py \
    > "$LOG_DIR/spawn.log" 2>&1 &
    record_pid "$!"
# A subscriber can make a topic appear even when robot spawning failed.
# Require actual messages before reporting a usable simulator.
for spec in "$ROBOT/chassis_odometry_gt nav_msgs/msg/Odometry" "$ROBOT/livox/lidar sensor_msgs/msg/PointCloud2"; do
    read -r input_topic input_type <<< "$spec"
    if ! timeout 35 ros2 topic echo --once --field header "/$input_topic" "$input_type" > "$LOG_DIR/input_${input_type##*/}.log" 2>&1; then
        echo "Simulation input missing: /$input_topic. Inspect $LOG_DIR/spawn.log and gazebo.log" >&2
        bash "$WS/stop_sim.sh"
        exit 2
    fi
done

nohup ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    > "$LOG_DIR/clock_bridge.log" 2>&1 &
    record_pid "$!"

# ---------------------------------------------------------------- explorers
if [ "$START_EXPLORE" = 1 ]; then
    if [ "$EXPLORE_MODE" = "patrol" ]; then
        echo "[2.5/4] starting kinematic blue patrol"
        nohup python3 "$HERE/blue_patrol.py" --ros-args -p use_sim_time:=true \
            > "$LOG_DIR/blue_patrol.log" 2>&1 &
            record_pid "$!"
    else
    echo "[2.5/4] starting blue NeuPAN bridges + goal feeders: $EXPLORE_ROBOTS"
    for ns in $EXPLORE_ROBOTS; do
        GOALS=""
        case "$ns" in
            *robot1) GOALS="[-8.0,4.0,-8.0,-10.0]" ;;
            *robot2) GOALS="[9.0,8.0,8.0,-10.0]" ;;
        esac
        MAP_ARGS=""
        if [ -n "$GLOBAL_MAP" ]; then
            MAP_ARGS="-p use_global_planner:=true -p global_map:=$GLOBAL_MAP"
        fi
        nohup python3 "$HERE/neupan_ros2_bridge.py" --ros-args \
            -r __node:="neupan_bridge_$ns" \
            -r /neupan_status:=/$ns/neupan_status \
            -r /neupan_obstacles:=/$ns/neupan_obstacles \
            -r /neupan_plan:=/$ns/neupan_plan \
            -r /neupan_ref_state:=/$ns/neupan_ref_state \
            -r /neupan_initial_path:=/$ns/neupan_initial_path \
            -r /neupan_global_path:=/$ns/neupan_global_path \
            -r /neupan_goal:=/$ns/neupan_goal \
            -r /neupan_guide:=/$ns/neupan_guide \
            -r /neupan_map:=/$ns/neupan_map \
            -r /neupan_cancel:=/$ns/neupan_cancel \
            -r /neupan_set_params:=/$ns/neupan_set_params \
            -r /neupan_set_map:=/$ns/neupan_set_map \
            -r /neupan_save_map:=/$ns/neupan_save_map \
            -r /dune_point_markers:=/$ns/dune_point_markers \
            -r /nrmp_point_markers:=/$ns/nrmp_point_markers \
            --params-file "$HERE/bridge_params.yaml" "${LIDAR_PARAMS[@]}" \
            -p robot_ns:="$ns" -p use_sim_time:=true \
            -p publish_visualization:=false -p publish_tf:=false -p relay_robot_tf:=false \
            -p use_startup_waypoints:=false \
            -p goal_topic:="/$ns/goal_pose" \
            -p initial_path_topic:="/$ns/initial_path" \
            -p odom_topic:="/$ns/chassis_odometry_gt" \
            -p points_topic:="/$ns/livox/lidar" \
            -p max_linear_speed:=1.0 -p max_linear_accel:=1.0 -p cmd_filter_tau:=0.15 \
            "${LEGACY_LIDAR_HEIGHT_ARGS[@]}" -p lateral_deadband:=0.0 $MAP_ARGS \
            > "$LOG_DIR/blue_bridge_$ns.log" 2>&1 &
            record_pid "$!"
        # give the bridge time to load NeuPAN before the first goal is published
        sleep 6
        nohup python3 "$HERE/blue_goal_feeder.py" --ros-args -r __ns:="/$ns" \
            -p robot_ns:="$ns" -p use_sim_time:=true -p period:=60.0 -p goals:="$GOALS" \
            > "$LOG_DIR/feeder_$ns.log" 2>&1 &
            record_pid "$!"
    done
    fi
fi

if [ "$START_REFEREE" = 1 ]; then
    nohup ros2 launch rmu_gazebo_simulator referee_system.launch.py \
        > "$LOG_DIR/referee.log" 2>&1 &
        record_pid "$!"
fi

# ---------------------------------------------------------------- bridge
if [ "$SIM_GIMBAL" = 1 ]; then
    HEADING_ARGS=()
    if [ "$FOLLOW_TRAVEL" = 1 ]; then HEADING_ARGS+=(--follow-travel); fi
    nohup python3 "$WS/runtime/sim_gimbal_reference.py" --robot "$ROBOT" "${HEADING_ARGS[@]}" > "$LOG_DIR/gimbal_reference.log" 2>&1 &
    record_pid "$!"
fi
if [ "$START_BRIDGE" = 1 ]; then
    echo "[3/4] starting the NeuPAN bridge"
    EXTRA_ARGS=""
    if [ "$SIM_GIMBAL" = 1 ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p odom_topic:=/simulation/gimbal_reference/$ROBOT/odometry -p points_topic:=/$ROBOT/livox/lidar -r /$ROBOT/robot_base/chassis_cmd:=/simulation/gimbal_reference/$ROBOT/chassis_cmd"
    fi
    if [ "$WORLD" != "rmul_2025" ] && [ "$LIDAR_CONFIG" = legacy ]; then
        # Gazebo sentry: chassis is .076 m above the floor, sensor origin is
        # chassis + .400 m mount + .030 m sensor pose.  A world's floor z does
        # not change this clearance.  The raw-cloud bottom tail gave .557 m.
        EXTRA_ARGS="$EXTRA_ARGS -p lidar_height:=0.506"
    fi
    if [ -n "$GOAL" ]; then
        # rcl rejects the space-separated form; emit a proper double array
        GOAL_LIST=$(python3 -c "import sys; print(','.join(str(float(v)) for v in sys.argv[1:]))" $GOAL)
        # the planner.yaml waypoints belong to the RMUL field and would overwrite
        # startup_goal by adopting their last point; a --goal run must not use them
        EXTRA_ARGS="$EXTRA_ARGS -p startup_goal:=[$GOAL_LIST] -p use_startup_waypoints:=false"
    fi
    if [ "$WAIT_FOR_GOAL" = 1 ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p use_startup_waypoints:=false"
    fi
    if [ -n "$PLANNER_CONFIG" ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p planner_config:=$PLANNER_CONFIG"
    fi
    # extra ROS parameters for experiments, e.g. NEUPAN_BRIDGE_ARGS="-p local_inflation:=0.7"
    if [ -n "$GLOBAL_MAP" ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p use_global_planner:=true -p global_map:=$GLOBAL_MAP"
    fi
    if [ "$FAST_NAV" = 1 ] && [ "$MAPPING_MODE" = 0 ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p planner_config:=$HERE/planner_fast.yaml -p max_linear_speed:=2.5 -p max_linear_accel:=2.5 -p unknown_obstacle_padding:=0.55"
    fi
    if [ -n "${NEUPAN_BRIDGE_ARGS:-}" ]; then
        EXTRA_ARGS="$EXTRA_ARGS $NEUPAN_BRIDGE_ARGS"
    fi
    if [ "$MAPPING_MODE" = 1 ] && [ "$FIELD_SIM" = 0 ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p max_linear_speed:=1.8 -p max_linear_accel:=1.8 -p cmd_filter_tau:=0.12 -p local_inflation:=0.6"
    fi
    if [ "$FOLLOW_TRAVEL" = 1 ]; then EXTRA_ARGS="$EXTRA_ARGS -p simulation_travel_heading:=true"; fi
    if [ -n "$SIM_SPEED" ]; then
        # NeuPAN's solve is synchronous. Ten fresh solves per second keeps the
        # planning callback below the sensor backlog while the command bridge
        # continues publishing the latest command at its own rate.
        EXTRA_ARGS="$EXTRA_ARGS -p max_linear_speed:=$SIM_SPEED -p max_linear_accel:=$SIM_ACCEL -p cmd_filter_tau:=0.16 -p control_rate:=10.0"
    fi
    if [ "$FIELD_SIM" = 1 ]; then EXTRA_ARGS="$EXTRA_ARGS -p publish_tf:=true"; fi
    if [ "$START_SLAM" = 1 ]; then
        EXTRA_ARGS="$EXTRA_ARGS -p publish_mapping_observations:=true"
    fi
    # use_sim_time so that the TF / path / marker stamps match the Gazebo sensor stamps
    # (RViz drops clouds whose stamps are older than the TF cache otherwise)
    nohup python3 "$HERE/neupan_ros2_bridge.py" --ros-args \
        --params-file "$BRIDGE_CONFIG" "${LIDAR_PARAMS[@]}" -p robot_ns:="$ROBOT" -p use_sim_time:=true $EXTRA_ARGS \
        > "$LOG_DIR/neupan_bridge.log" 2>&1 &
        record_pid "$!"
    sleep 3
fi

# ---------------------------------------------------------------- slam
if [ "$START_SLAM" = 1 ]; then
    echo "      starting the SLAM map builder (/neupan_map)"
    MAP_ARGS=()
    if [ "$WORLD" = big_arena ]; then
        MAP_ARGS+=(--size 40 30 --center 0 0)
    elif [ "$WORLD" = rmuc_2025 ]; then
        # The mesh spans world x=0..29, y=0..16; include the whole arena.
        MAP_ARGS+=(--size 32 20 --center 14.5 8)
    fi
    if [ "$MAPPING_MODE" = 1 ]; then
        MAP_ARGS+=(--autosave "$HERE/map/generated/${WORLD}_mapping_latest")
    fi
    if [ "$LIDAR_CONFIG" != legacy ]; then MAP_ARGS+=(--obstacle-confirmations 3); fi
    if [ "$FIELD_SIM" = 1 ]; then MAP_ARGS+=(--obstacle-confirmation-window .5 --obstacle-confirmation-radius .85); fi
    nohup python3 "$HERE/web/map_builder.py" "${MAP_ARGS[@]}" --ros-args -p use_sim_time:=true \
        > "$LOG_DIR/map_builder.log" 2>&1 &
        record_pid "$!"
    sleep 1
fi

if [ "$MAPPING_MODE" = 1 ]; then
    EXPLORATION_ARGS=()
    if [ "$AUTO_MAP" = 1 ]; then EXPLORATION_ARGS+=(--auto); fi
    nohup python3 "$HERE/autonomous_mapper.py" "${EXPLORATION_ARGS[@]}" \
        --ros-args -p use_sim_time:=true > "$LOG_DIR/autonomous_mapper.log" 2>&1 &
        record_pid "$!"
fi

# ---------------------------------------------------------------- web
if [ "$START_WEB" = 1 ]; then
    echo "[4/5] starting the web view on http://127.0.0.1:$WEB_PORT/"
    nohup python3 "$HERE/web/web_server.py" --port "$WEB_PORT" > "$LOG_DIR/web.log" 2>&1 &
    record_pid "$!"
    sleep 2
    if [ "$OPEN_WEBPAGE" = 1 ]; then
        WEB_PAGE=nav
        if [ "$MAPPING_MODE" = 1 ]; then WEB_PAGE=mapping; fi
        nohup python3 "$HERE/open_webpage.py" "http://127.0.0.1:$WEB_PORT/$WEB_PAGE" \
            > "$LOG_DIR/webpage.log" 2>&1 &
        record_pid "$!"
    fi
fi

# ---------------------------------------------------------------- rviz
if [ "$START_RVIZ" = 1 ]; then
    echo "[4/4] starting RViz"
    RVIZ_CONFIG="$HERE/neupan.rviz"
    if [ "$MAPPING_MODE" = 1 ]; then RVIZ_CONFIG="$HERE/mapping.rviz"; fi
    nohup bash "$HERE/run_rviz.sh" -d "$RVIZ_CONFIG" --ros-args -p use_sim_time:=true \
        > "$LOG_DIR/rviz.log" 2>&1 &
        record_pid "$!"
else
    echo "[5/5] RViz not requested (use --rviz)"
fi

sleep 2
echo
echo "running:"
echo "  gazebo  pid $GAZEBO_PID   ($LOG_DIR/gazebo.log)"
echo "  topics : /$ROBOT/chassis_odometry_gt /$ROBOT/livox/lidar"
echo "  command: /$ROBOT/robot_base/chassis_cmd"
echo "  web    : http://127.0.0.1:$WEB_PORT/   (with --web)"
if [ "$MAPPING_MODE" = 1 ]; then
    echo "  mapping: http://127.0.0.1:$WEB_PORT/mapping"
else
    echo "  nav    : http://127.0.0.1:$WEB_PORT/nav"
fi
echo "  map    : /neupan_map   (with --slam;  save: ros2 topic pub --once /neupan_save_map ...)"
echo "  goal   : ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \\"
echo "             \"{header: {frame_id: map}, pose: {position: {x: 5.0, y: 0.0}}}\""
echo
echo "stop everything: $(dirname "$0")/stop_sim.sh"
