"""只启动 robot_state_publisher 和 RViz，用于检查 URDF。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """构造 URDF 可视化 LaunchDescription。"""
    package_share = get_package_share_directory("inspection_description")
    xacro_file = os.path.join(
        package_share,
        "urdf",
        "inspection_robot.urdf.xacro",
    )
    rviz_file = os.path.join(
        package_share,
        "rviz",
        "inspection.rviz",
    )

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_file, "-f", "base_footprint"],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
