"""启动巡检机器人、室内 Gazebo 世界、桥接和 RViz。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """构造主仿真 LaunchDescription。"""
    package_share = get_package_share_directory("inspection_description")

    xacro_file = os.path.join(
        package_share,
        "urdf",
        "inspection_robot.urdf.xacro",
    )
    world_file = os.path.join(
        package_share,
        "worlds",
        "inspection_world.sdf",
    )
    bridge_file = os.path.join(
        package_share,
        "config",
        "bridge.yaml",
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

    use_rviz = LaunchConfiguration("rviz")

    gz_sim = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-v", "4", world_file],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            },
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        parameters=[
            {
                "config_file": bridge_file,
                "use_sim_time": True,
            },
        ],
        output="screen",
    )

    # 等待 Gazebo 服务就绪，再通过 /robot_description 生成实体。
    spawn_robot = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-topic", "/robot_description",
                    "-name", "inspection_robot",
                    "-x", "0.0",
                    "-y", "0.0",
                    "-z", "0.02",
                ],
                output="screen",
            ),
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="是否启动 RViz2",
        ),
        gz_sim,
        robot_state_publisher,
        bridge,
        spawn_robot,
        rviz,
    ])
