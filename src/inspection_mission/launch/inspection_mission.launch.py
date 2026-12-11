# 启动多航点巡检任务客户端。
#
# 前置运行：
# 1. inspection_description/gazebo.launch.py
# 2. inspection_description/localization.launch.py
# 3. inspection_description/navigation.launch.py
#
# 本 Launch 只启动任务客户端，不负责启动 SLAM 或 Nav2 服务端。
"""启动顺序巡检任务客户端."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """创建任务参数、启动开关和巡检任务节点."""
    package_share = get_package_share_directory('inspection_mission')
    default_params_file = os.path.join(
        package_share,
        'config',
        'inspection_waypoints.yaml',
    )

    params_file = LaunchConfiguration('params_file')
    auto_start = LaunchConfiguration('auto_start')
    use_sim_time = LaunchConfiguration('use_sim_time')

    mission_node = Node(
        package='inspection_mission',
        executable='waypoint_mission_node',
        name='waypoint_mission_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            params_file,
            {
                # 后写入的参数会覆盖 YAML 中的同名参数。
                'auto_start': auto_start,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        # 允许实验时改用另一份航点文件，而不修改源码。
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='巡检任务参数 YAML 文件路径',
        ),
        # false 时先启动客户端，确认 Nav2 稳定后再调用 /start_mission。
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='是否自动开始多航点巡检',
        ),
        # Gazebo 中使用 /clock，因此 ROS 节点需要 use_sim_time=true。
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='是否使用 Gazebo 仿真时钟',
        ),
        mission_node,
    ])
