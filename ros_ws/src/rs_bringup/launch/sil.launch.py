"""SIL drive profile: robot_state_publisher + ros2_control (RsoSilSystem: transport client ->
wire protocol -> real firmware core -> plant) + joint_state_broadcaster + diff_drive_controller.

ros2 launch rs_bringup sil.launch.py [scenario:=<file.json>] [hardware:=sil|mock]
    [auto_arm:=true|false]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("rs_description")
    bringup = FindPackageShare("rs_bringup")
    scenario = LaunchConfiguration("scenario")
    hardware = LaunchConfiguration("hardware")
    controllers = PathJoinSubstitution([bringup, "config", "controllers.yaml"])
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                PathJoinSubstitution([desc, "urdf", "rso_amr.urdf.xacro"]),
                " ros2_control_hardware:=",
                hardware,
                " sil_scenario:=",
                scenario,
                " auto_arm:=",
                LaunchConfiguration("auto_arm"),
            ]
        ),
        value_type=str,
    )
    spawner = lambda name, extra=(): Node(  # noqa: E731
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            name,
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            controllers,
            *extra,
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value=PathJoinSubstitution([bringup, "scenarios", "nominal_mission.json"]),
            ),
            DeclareLaunchArgument("hardware", default_value="sil"),
            # false: the firmware stays DISARMED until the host safety supervisor arms it
            DeclareLaunchArgument("auto_arm", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[controllers],
                output="screen",
            ),
            spawner("joint_state_broadcaster"),
            spawner("diff_drive_controller"),
        ]
    )
