"""SIL mission profile: navigation profile + host safety supervisor + mission manager.

Command path (ADR 0003): Nav2 -> /rso/cmd_vel/nav -> rso_safety_node (supervisor, arbiter,
protective field) -> /diff_drive_controller/cmd_vel -> RsoSilSystem -> firmware. The firmware
starts DISARMED (auto_arm:=false); motion needs an explicit operator ARM:

  ros2 service call /rso_safety_node/arm std_srvs/srv/Trigger
  ros2 action send_goal /rso/execute_mission rs_interfaces/action/ExecuteMission \
      "{mission_id: M-1, stations: [pick_a, dock], dwell_s: 1.0}"
  ros2 service call /rso_safety_node/estop std_srvs/srv/Trigger
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("rs_bringup")
    cfg = lambda name: PathJoinSubstitution([bringup, "config", name])  # noqa: E731
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value=PathJoinSubstitution([bringup, "scenarios", "nominal_mission.json"]),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup, "launch", "nav.launch.py"])
                ),
                launch_arguments={
                    "scenario": LaunchConfiguration("scenario"),
                    "nav_cmd_topic": "/rso/cmd_vel/nav",
                    "auto_arm": "false",
                }.items(),
            ),
            Node(
                package="rs_autonomy",
                executable="rso_safety_node",
                name="rso_safety_node",
                output="screen",
                parameters=[cfg("safety.yaml")],
            ),
            Node(
                package="rs_autonomy",
                executable="rso_mission_node",
                name="rso_mission_node",
                output="screen",
                parameters=[cfg("stations.yaml")],
            ),
        ]
    )
