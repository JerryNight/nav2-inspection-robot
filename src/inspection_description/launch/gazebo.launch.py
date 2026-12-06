"""启动巡检机器人、室内 Gazebo 世界、桥接和 RViz。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    controllers_file = os.path.join(
        package_share,
        "config",
        "controllers.yaml",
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

    # Gazebo 实体创建完成后，gz_ros2_control 才会创建 controller_manager。
    spawn_robot_node = Node(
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
    )

    spawn_robot = TimerAction(
        period=4.0,
        actions=[spawn_robot_node],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30.0",
            "--service-call-timeout", "60.0",
        ],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30.0",
            "--service-call-timeout", "60.0",
            "--param-file", controllers_file,
            "--controller-ros-args",
            (
                "--ros-args "
                "-r /diff_drive_controller/cmd_vel:=/cmd_vel_stamped "
                "-r /diff_drive_controller/odom:=/odom"
            ),
        ],
        output="screen",
    )

    # Jazzy 的 diff_drive_controller 订阅 TwistStamped。
    # 上层继续使用标准 /cmd_vel Twist。
    twist_stamper = Node(
        package="twist_stamper",
        executable="twist_stamper",
        parameters=[
            {
                "frame_id": "base_footprint",
                "use_sim_time": True,
            },
        ],
        remappings=[
            ("cmd_vel_in", "/cmd_vel"),
            ("cmd_vel_out", "/cmd_vel_stamped"),
        ],
        output="screen",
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
        twist_stamper,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_robot_node,
                on_exit=[joint_state_broadcaster_spawner],
            ),
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[diff_drive_controller_spawner],
            ),
        ),
        spawn_robot,
        rviz,
    ])
