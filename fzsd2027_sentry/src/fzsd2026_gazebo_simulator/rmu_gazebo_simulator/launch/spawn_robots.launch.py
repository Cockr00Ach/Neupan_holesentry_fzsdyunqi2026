import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString
from xmacro.xmacro4sdf import XMLMacro4sdf

from sdformat_tools.urdf_generator import UrdfGenerator


def generate_launch_description():
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")
    pkg_fzsd2026_robot_description = get_package_share_directory(
        "fzsd2026_robot_description"
    )

    robot_xmacro_path = os.path.join(
        pkg_fzsd2026_robot_description,
        "resource",
        "xmacro",
        "fzsd2026_sentry_robot.sdf.xmacro",
    )
    bridge_config = os.path.join(pkg_simulator, "config", "ros_gz_bridge.yaml")
    robot_config = os.path.join(pkg_simulator, "config", "base_params.yaml")

    # Get spawn robot init pose.  run_sim.sh passes the selected world through
    # GZ_WORLD_NAME (the launch arguments are not available at generation time);
    # without it the top-level `world:` key keeps the old rmul behaviour.
    gz_world_path = os.environ.get(
        "GZ_WORLD_YAML", os.path.join(pkg_simulator, "config", "gz_world.yaml"))
    with open(gz_world_path) as file:
        config = yaml.safe_load(file)
        selected_world = os.environ.get("GZ_WORLD_NAME") or config.get("world")
        robots = config["robots"].get(selected_world)
    if robots is None:
        raise RuntimeError(
            f"no robots for world {selected_world!r} in {gz_world_path}")

    # Mapping runs can spawn just the mapping robot so parked peers do not
    # become permanent obstacles in the saved map.  Leave normal launches intact.
    requested_robots = os.environ.get("NEUPAN_SPAWN_ROBOTS")
    if requested_robots is not None:
        requested_names = set(requested_robots.replace(",", " ").split())
        available_names = [robot["name"] for robot in robots]
        robots = [robot for robot in robots if robot["name"] in requested_names]
        if not robots:
            raise RuntimeError(
                f"NEUPAN_SPAWN_ROBOTS={requested_robots!r} matches no robots "
                f"for world {selected_world!r}; available: {available_names}")

    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(robot_xmacro_path)

    ld = LaunchDescription()

    # The 1080p camera is the most expensive sensor of the robot; navigation-only runs
    # (NeuPAN, A*, ...) do not need it and the whole simulation runs ~20-30% faster
    # without it. Set GAZEBO_DISABLE_CAMERA=1 to spawn the robots without a camera.
    disable_camera = os.environ.get("GAZEBO_DISABLE_CAMERA", "0") in ("1", "true", "True")

    lidar_overrides = {}
    if os.environ.get('SENTRY_SIM_LIDAR_CONFIG'):
        from runtime.sim_lidar import load_sim_lidar
        _, lidar_overrides = load_sim_lidar(os.environ['SENTRY_SIM_LIDAR_CONFIG'])

    for robot in robots:
        # Generate SDF from xmacro
        xmacro.generate({
            "global_initial_color": robot["color"],
            "global_camera": "False" if disable_camera else "True",
            **lidar_overrides,
        })
        robot_xml = xmacro.to_string()

        # Generate URDF from SDF
        urdf_generator = UrdfGenerator()
        urdf_generator.parse_from_sdf_string(robot_xml)
        robot_urdf_xml = urdf_generator.to_string()

        # replace the <robot_name> in the bridge config file
        aft_replace_ros_bridge_params = ReplaceString(
            source_file=bridge_config,
            replacements={"<robot_name>": robot["name"]},
        )

        spawn_robot = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-string",
                robot_xml,
                "-name",
                robot["name"],
                "-allow_renaming",
                "true",
                "-x",
                robot["x_pose"],
                "-y",
                robot["y_pose"],
                "-z",
                robot["z_pose"],
                "-Y",
                robot["yaw"],
            ],
        )

        robot_base = Node(
            package="rmoss_gz_base",
            executable="rmua19_robot_base",
            namespace=robot["name"],
            parameters=[robot_config, {
                "robot_name": robot["name"],
                # Velocity commands already define the chassis motion.  Leaving the
                # default follow_yaw=True makes a robot without a command (e.g. a
                # parked blue car) spin to follow the gimbal and tip over.
                "chassis_controller.follow_yaw": False,
            }],
        )

        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=robot["name"],
            remappings=remappings,
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": robot_urdf_xml,
                }
            ],
        )

        robot_ign_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            namespace=robot["name"],
            parameters=[{"config_file": aft_replace_ros_bridge_params}],
        )

        # Note: the old /world/default/level/set_performer call is intentionally not
        # used anymore.  The RMUL world (and the primitive big_arena world) have no
        # <level> elements, so the service does not exist and only delays the launch.

        ld.add_action(spawn_robot)
        ld.add_action(robot_base)
        ld.add_action(robot_state_publisher)
        ld.add_action(robot_ign_bridge)

    return ld
