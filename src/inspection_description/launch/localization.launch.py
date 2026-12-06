"""使用固定地图启动 Nav2 map_server 和 AMCL。

运行本 Launch 前必须先启动 Gazebo、ros2_control 和传感器：
    ros2 launch inspection_description gazebo.launch.py rviz:=false

不要同时启动 slam_mapping.launch.py：
    slam_toolbox 与 AMCL 都会发布 map -> odom。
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
    """构造 map_server + AMCL + RViz 定位 LaunchDescription。"""
    package_share = get_package_share_directory("inspection_description")
    nav2_share = get_package_share_directory("nav2_bringup")

    default_map_file = os.path.join(
        package_share,
        "maps",
        "my_first_map.yaml",
    )
    params_file = os.path.join(
        package_share,
        "config",
        "localization.yaml",
    )
    rviz_file = os.path.join(
        package_share,
        "rviz",
        "localization.rviz",
    )

    # 官方 localization Launch 负责：
    #   1. 启动 map_server；
    #   2. 启动 AMCL；
    #   3. 启动 Lifecycle Manager；
    #   4. 自动 configure/activate 两个节点。
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_share,
                "launch",
                "localization_launch.py",
            ),
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": params_file,
            "use_sim_time": "true",
            "autostart": "true",
            "use_composition": "False",
            "use_respawn": "False",
            "log_level": "info",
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
            "map",
            default_value=default_map_file,
            description="AMCL/Map Server 使用的地图 YAML 文件",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="是否启动定位 RViz",
        ),
        localization,
        rviz,
    ])
