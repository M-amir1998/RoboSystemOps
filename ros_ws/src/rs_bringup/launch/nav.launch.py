"""SIL navigation profile: the SIL drive profile plus EKF, map_server + AMCL and Nav2.

TF owners (one per edge): robot_state_publisher (base_link -> sensors), EKF (odom -> base_link),
AMCL (map -> odom). The map frame is the SIL world frame.

Nav2's velocity output goes to `nav_cmd_topic`. By default that is the diff_drive_controller
input; the safety profile points it at the command arbiter instead (ADR 0003: one command path).

ros2 launch rs_bringup nav.launch.py [scenario:=<file.json>] [nav_cmd_topic:=<topic>]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

LOCALIZATION = ["map_server", "amcl"]
NAVIGATION = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def generate_launch_description():
    bringup = FindPackageShare("rs_bringup")
    nav2_params = PathJoinSubstitution([bringup, "config", "nav2.yaml"])
    cmd_topic = LaunchConfiguration("nav_cmd_topic")
    common = [nav2_params, {"use_sim_time": False}]

    def nav2_node(package, executable, name, extra_params=(), remap_cmd=False):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=[*common, *extra_params],
            remappings=[("cmd_vel", cmd_topic)] if remap_cmd else [],
        )

    def manager(name, nodes):
        return Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name=name,
            output="screen",
            parameters=[
                {
                    "autostart": True,
                    "node_names": nodes,
                    "bond_timeout": 10.0,
                    "use_sim_time": False,
                }
            ],
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value=PathJoinSubstitution([bringup, "scenarios", "nominal_mission.json"]),
            ),
            DeclareLaunchArgument(
                "map", default_value=PathJoinSubstitution([bringup, "maps", "warehouse.yaml"])
            ),
            DeclareLaunchArgument("nav_cmd_topic", default_value="/diff_drive_controller/cmd_vel"),
            DeclareLaunchArgument("auto_arm", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup, "launch", "sil.launch.py"])
                ),
                launch_arguments={
                    "scenario": LaunchConfiguration("scenario"),
                    "auto_arm": LaunchConfiguration("auto_arm"),
                }.items(),
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[PathJoinSubstitution([bringup, "config", "ekf.yaml"])],
            ),
            nav2_node(
                "nav2_map_server",
                "map_server",
                "map_server",
                [{"yaml_filename": LaunchConfiguration("map")}],
            ),
            nav2_node("nav2_amcl", "amcl", "amcl"),
            manager("lifecycle_manager_localization", LOCALIZATION),
            nav2_node("nav2_controller", "controller_server", "controller_server", remap_cmd=True),
            nav2_node("nav2_planner", "planner_server", "planner_server"),
            nav2_node("nav2_behaviors", "behavior_server", "behavior_server", remap_cmd=True),
            nav2_node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
            manager("lifecycle_manager_navigation", NAVIGATION),
        ]
    )
