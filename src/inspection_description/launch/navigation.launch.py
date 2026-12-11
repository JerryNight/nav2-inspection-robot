"""启动 NavigateToPose 所需的 Nav2 导航节点。

前置条件：
1. Gazebo、ros2_control 和传感器已经启动；
2. localization.launch.py 已启动 map_server 和 AMCL；
3. slam_toolbox 必须关闭。

本 Launch 只启动自主导航所需组件，不启动 route_server 和 docking_server，
以减少 WSL 中的 CPU 与内存开销。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    """构造 NavFn + RPP + BT Navigator 导航 LaunchDescription."""
    # 读取本包安装到 share 目录下的参数文件和 RViz 视图。
    # 运行资源不能从源码目录读取，否则部署到其他机器后会找不到。
    package_share = get_package_share_directory("inspection_description")

    params_file = os.path.join(
        package_share,
        "config",
        "navigation.yaml",
    )
    rviz_file = os.path.join(
        package_share,
        "rviz",
        "navigation.rviz",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")

    # Nav2 的各服务端都是 LifecycleNode。
    # lifecycle_manager 会按顺序执行 configure 和 activate；缺少任何一个节点，
    # Nav2 都不会进入完整可导航状态。
    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "bt_navigator",
    ]

    # 局部路径控制器：根据全局路径和局部 Costmap 计算速度命令。
    # 这里把 controller_server 常规定的 cmd_vel 重映射为 cmd_vel_nav，
    # 留给速度平滑器和碰撞监控继续处理，避免绕过安全层。
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=[params_file],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
            ("cmd_vel", "cmd_vel_nav"),
        ],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 全局规划器：在 map 坐标系和全局 Costmap 上生成到达目标的路径。
    # 它只负责“怎么走”，不直接产生轮速。
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=[params_file],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 恢复行为服务器：当导航失败时执行原地旋转、后退或等待等恢复动作。
    # 恢复行为同样先发送到 cmd_vel_nav，不能绕过安全链。
    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        parameters=[params_file],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
            ("cmd_vel", "cmd_vel_nav"),
        ],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 速度平滑器：限制线速度、角速度和加速度，把突变的速度命令平滑化。
    # 输入是 cmd_vel_nav，默认输出是 cmd_vel_smoothed。
    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        parameters=[params_file],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
            # 将平滑器默认订阅的 cmd_vel 改为 Nav2 内部命令 cmd_vel_nav。
            ("cmd_vel", "cmd_vel_nav"),
        ],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 最终安全门：读取 LiDAR 和机器人 footprint，检查停止区与未来碰撞风险。
    # 只有这个节点通过检查后，命令才会以 /cmd_vel 交给 twist_stamper。
    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        parameters=[params_file],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 行为树导航入口：提供 /navigate_to_pose 和
    # /navigate_through_poses Action，并组织规划、控制与恢复流程。
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        parameters=[params_file],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        respawn=use_respawn,
        respawn_delay=2.0,
        output="screen",
    )

    # 导航 Lifecycle 管理器：统一配置、激活、停用和关闭上面的 Nav2 服务端。
    # 单独启动节点并不会自动进入 active，必须由该管理器完成状态迁移。
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        parameters=[
            {"autostart": autostart},
            {"node_names": lifecycle_nodes},
        ],
        output="screen",
    )

    # 导航可视化：显示地图、TF、Costmap、全局路径、局部路径和机器人模型。
    # rviz 是观察工具，不参与导航计算，可以通过 rviz:=false 关闭以节省资源。
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        # Launch 参数：
        # use_sim_time 使用 Gazebo /clock；
        # autostart 自动激活 Lifecycle 节点；
        # use_respawn 控制进程异常退出后是否重启；
        # rviz 控制是否启动导航视图。
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="是否使用 Gazebo 仿真时钟",
        ),
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="是否自动配置并激活 Nav2 Lifecycle 节点",
        ),
        DeclareLaunchArgument(
            "use_respawn",
            default_value="False",
            description="Nav2 进程异常退出后是否自动重启",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="是否同时启动导航 RViz 视图",
        ),
        # 将该 Launch 创建的所有节点统一设置为仿真时间。
        SetParameter(name="use_sim_time", value=use_sim_time),
        controller_server,
        planner_server,
        behavior_server,
        velocity_smoother,
        collision_monitor,
        bt_navigator,
        lifecycle_manager,
        rviz,
    ])
