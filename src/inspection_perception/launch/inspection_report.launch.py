"""启动巡检报告与目标可视化节点."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """创建报告目录、结果话题和 Marker 话题参数."""
    output_directory = LaunchConfiguration('output_directory')
    result_topic = LaunchConfiguration('result_topic')
    marker_topic = LaunchConfiguration('marker_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')

    report_node = Node(
        package='inspection_perception',
        executable='inspection_report_node',
        name='inspection_report_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'output_directory': output_directory,
                'result_topic': result_topic,
                'marker_topic': marker_topic,
                'marker_frame': 'map',
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'output_directory',
            default_value=os.path.expanduser('~/ros2_data/inspection_reports'),
            description='巡检汇总报告输出目录',
        ),
        DeclareLaunchArgument(
            'result_topic',
            default_value='/inspection/capture_result',
            description='结构化抓拍结果输入话题',
        ),
        DeclareLaunchArgument(
            'marker_topic',
            default_value='/inspection/target_markers',
            description='RViz 目标 MarkerArray 输出话题',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='是否使用 Gazebo 仿真时钟',
        ),
        report_node,
    ])
