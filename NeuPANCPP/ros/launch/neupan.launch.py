"""Start the NeuPAN controller and, optionally, its RViz view."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("neupan_cpp")
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    controller = Node(
        package="neupan_cpp",
        executable="neupan_node",
        output="screen",
        parameters=[{
            "config_file": ParameterValue(LaunchConfiguration("config_file"), value_type=str),
            "dune_checkpoint": ParameterValue(
                LaunchConfiguration("dune_checkpoint"), value_type=str
            ),
            "use_sim_time": sim_time,
        }],
        remappings=[("/neupan_cmd_vel", LaunchConfiguration("cmd_vel_topic"))],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "dune_checkpoint",
            description="Absolute path to the NPTF .bin matching config_file.",
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([package_share, "config", "burger.yaml"]),
            description="NeuPAN planner YAML.",
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true", choices=["true", "false"]
        ),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution([package_share, "rviz", "neupan.rviz"]),
        ),
        controller,
        rviz,
    ])
