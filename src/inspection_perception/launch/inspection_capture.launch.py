"""启动巡检抓拍节点."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """创建抓拍参数、输出目录和仿真时间配置."""
    package_share = get_package_share_directory('inspection_perception')
    default_params_file = os.path.join(
        package_share,
        'config',
        'capture.yaml',
    )

    params_file = LaunchConfiguration('params_file')
    output_directory = LaunchConfiguration('output_directory')
    use_sim_time = LaunchConfiguration('use_sim_time')

    capture_node = Node(
        package='inspection_perception',
        executable='inspection_capture_node',
        name='inspection_capture_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            params_file,
            {
                # Launch 参数最后写入，因此可以覆盖 YAML 中的同名值。
                'output_directory': output_directory,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='巡检抓拍参数 YAML 文件路径',
        ),
        DeclareLaunchArgument(
            'output_directory',
            default_value=os.path.expanduser(
                '~/ros2_data/inspection_capture'
            ),
            description='图像和 JSON 元数据输出目录',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='是否使用 Gazebo 仿真时钟',
        ),
        capture_node,
    ])
