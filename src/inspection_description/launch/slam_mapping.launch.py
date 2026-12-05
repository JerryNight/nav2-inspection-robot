"""启动 slam_toolbox 在线异步建图和 RViz 建图界面。

标准建图由三个来源组合：
1. Gazebo/机器人驱动发布 /scan、odom 和 TF；
2. slam_toolbox 根据扫描匹配估计 map -> odom；
3. RViz 订阅 /map、/scan、TF 进行显示。

本 Launch 不启动 Gazebo，也不启动底盘控制器。必须先运行：
    ros2 launch inspection_description gazebo.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """构造 SLAM 建图 LaunchDescription。

    步骤：
    1. 找到项目专用 SLAM 参数和 RViz 配置；
    2. 包含 slam_toolbox 官方 online_async Launch；
    3. 把官方 Node 的参数文件替换成本项目 YAML；
    4. 启用仿真时间并自动完成 Lifecycle configure/activate；
    5. 可选启动项目建图 RViz。
    """
    package_share = get_package_share_directory("inspection_description")
    slam_share = get_package_share_directory("slam_toolbox")

    slam_params_file = os.path.join(
        package_share,
        "config",
        "slam_mapping.yaml",
    )
    rviz_file = os.path.join(
        package_share,
        "rviz",
        "slam_mapping.rviz",
    )

    # 直接复用 slam_toolbox 官方 Launch，而不是重新写一遍 Lifecycle 序列。
    # 官方 Launch 会完成：
    #   LifecycleNode 创建
    #   configure transition
    #   activate transition
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                slam_share,
                "launch",
                "online_async_launch.py",
            ),
        ),
        launch_arguments={
            # 使用项目自己的参数，而不是 /opt/ros 中的默认参数。
            "slam_params_file": slam_params_file,
            # 所有 TF、扫描和控制器都使用 Gazebo /clock。
            "use_sim_time": "true",
            # Launch 启动后自动 configure + activate。
            "autostart": "true",
            # 当前没有 Nav2 Lifecycle Manager bond；由官方 Launch 自己激活。
            "use_lifecycle_manager": "false",
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="是否启动建图 RViz",
        ),
        slam_toolbox,
        rviz,
    ])
