# Nav2 室内巡检机器人

这是一个基于 ROS 2 Jazzy 和 Gazebo Harmonic 的室内巡检机器人项目。

## 当前完成内容

当前项目已经包含：

- 模块化 Xacro 机器人模型；
- 基于 `ros2_control` 的差速驱动底盘；
- `gz_ros2_control` Gazebo 仿真硬件接口；
- `joint_state_broadcaster` 和 `diff_drive_controller`；
- Jazzy 差速控制器所需的 `Twist` 到 `TwistStamped` 转换；
- 360° 二维激光雷达；
- RGB 相机和 CameraInfo；
- 包含房间、走廊、门洞、障碍物和三个目标的室内环境；
- 基于 YAML 的 `ros_gz_bridge` 配置；
- `robot_state_publisher` 和 RViz 可视化；
- 使用 slam_toolbox 建立地图；
- 使用 AMCL 在固定地图上进行定位；
- 使用 NavFn、Regulated Pure Pursuit 和 Behavior Tree 进行自主导航；
- 顺序执行多个巡检航点的任务客户端；
- 图像、CameraInfo、LiDAR 和机器人位姿的巡检抓拍；
- HSV 红色目标检测和 Camera-LiDAR 二维融合定位；
- 巡检报告和 RViz 目标 MarkerArray 显示。

## 底盘控制架构

```text
/cmd_vel [geometry_msgs/msg/Twist]
    ↓ twist_stamper
/cmd_vel_stamped [geometry_msgs/msg/TwistStamped]
    ↓
diff_drive_controller
    ↓ ros2_control 命令接口
controller_manager
    ↓
gz_ros2_control/GazeboSimSystem
    ↓
Gazebo 轮子关节与物理引擎
```

底盘反馈链：

```text
Gazebo 关节状态
    ↓ gz_ros2_control
ros2_control 状态接口
    ├── joint_state_broadcaster → /joint_states
    └── diff_drive_controller → /odom 和 odom → base_footprint
```

## 软件包结构

```text
src/
├── inspection_description
│   ├── config/
│   ├── launch/
│   ├── maps/
│   ├── rviz/
│   ├── urdf/
│   └── worlds/
├── inspection_interfaces
│   ├── msg/
│   └── srv/
├── inspection_mission
│   ├── config/
│   ├── launch/
│   └── src/
└── inspection_perception
    ├── config/
    ├── launch/
    └── src/
```

各软件包职责：

- `inspection_description`：机器人模型、Gazebo 世界、底盘控制、SLAM、AMCL 和 Nav2 启动配置；
- `inspection_interfaces`：巡检抓拍和巡检结果使用的自定义消息、服务；
- `inspection_mission`：按顺序调度巡检航点，并调用抓拍服务；
- `inspection_perception`：图像抓拍、红色目标检测、LiDAR 融合定位和巡检报告。

## 构建

```bash
cd ~/project/nav2_inspection_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 启动 Gazebo 仿真

```bash
ros2 launch inspection_description gazebo.launch.py
```

不启动 RViz：

```bash
ros2 launch inspection_description gazebo.launch.py rviz:=false
```

只显示 URDF，不启动 Gazebo：

```bash
ros2 launch inspection_description display_robot.launch.py
```

## SLAM 和 AMCL 启动前的 TF 链

```text
odom
└── base_footprint
    └── base_link
        ├── front_caster_wheel
        ├── rear_caster_wheel
        ├── left_wheel
        ├── right_wheel
        ├── lidar_link
        └── camera_link
            └── camera_optical_frame
```

只有 SLAM 或 AMCL 启动后，才会发布：

```text
map -> odom
```

## 主要 Topic

```text
/clock
/cmd_vel
/cmd_vel_stamped
/odom
/scan
/camera/image_raw
/camera/camera_info
/joint_states
/tf
/tf_static
```

迁移到 `ros2_control` 后，Gazebo bridge 只负责传输 `/clock`、`/scan`
和相机相关 Topic。底盘速度命令、里程计、关节状态和里程计 TF 不再通过
`ros_gz_bridge` 传输。

## 使用 SLAM 建图

先启动 Gazebo，再启动在线异步 SLAM：

```bash
ros2 launch inspection_description slam_mapping.launch.py
```

建图节点会发布：

```text
/map
map -> odom
```

保存当前栅格地图：

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/project/nav2_inspection_ws/src/inspection_description/maps/inspection_map
```

项目中的版本化地图文件位于：

```text
src/inspection_description/maps/inspection_map.pgm
src/inspection_description/maps/inspection_map.yaml
```

Gazebo 还会发布仅用于仿真评估的模型真实位姿：

```text
/ground_truth/model_pose
```

该 Topic 不属于 TF，不能作为导航输入。

## 使用 AMCL 定位

先启动 Gazebo，再加载固定地图和 AMCL：

```bash
ros2 launch inspection_description localization.launch.py
```

默认地图是：

```text
maps/my_first_map.yaml
```

使用其他地图：

```bash
ros2 launch inspection_description localization.launch.py \
  map:=/absolute/path/to/map.yaml
```

不要同时运行 `slam_mapping.launch.py`。AMCL 和 slam_toolbox 都会发布
`map -> odom`，同时运行会导致这两个 TF 来源冲突。

可以在 RViz 中使用 `2D Pose Estimate` 设置初始位姿。仿真参数文件默认使用
初始位姿 `(0, 0, 0)`，方便重复实验。

常用定位检查：

```bash
ros2 topic echo /amcl_pose --once
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map odom \
  --ros-args -p use_sim_time:=true
```

## 检查底盘控制器

```bash
ros2 control list_controllers
ros2 topic info /joint_states --verbose
ros2 topic info /odom --verbose
ros2 topic info /cmd_vel_stamped --verbose
```

预期控制器状态：

```text
joint_state_broadcaster    active
diff_drive_controller      active
```

## 检查传感器坐标系

```bash
ros2 topic echo /scan --once --field header.frame_id
ros2 topic echo /camera/image_raw --once --field header.frame_id
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_link lidar_link
ros2 run tf2_tools view_frames
```

预期传感器 frame：

```text
/scan              -> lidar_link
/camera/image_raw  -> camera_optical_frame
```

## Nav2 自主导航

先启动 Gazebo 和 AMCL，再启动 Nav2 导航节点：

```bash
ros2 launch inspection_description navigation.launch.py
```

导航系统使用：

```text
planner_server       NavFn 全局路径规划器
controller_server    Regulated Pure Pursuit 局部控制器
bt_navigator         NavigateToPose 行为树导航入口
behavior_server      旋转、后退和等待恢复行为
velocity_smoother    线速度、角速度和加速度限制
collision_monitor    LiDAR 最终安全停车检查
```

速度命令处理链：

```text
controller_server / behavior_server
    → /cmd_vel_nav
    → velocity_smoother
    → /cmd_vel_smoothed
    → collision_monitor
    → /cmd_vel
    → twist_stamper
    → diff_drive_controller
```

运行多航点任务前，先验证单个导航目标：

```bash
ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose:
    {header: {frame_id: map},
     pose:
      {position: {x: -3.5, y: 2.25, z: 0.0},
       orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}}}" \
  --feedback
```

## 顺序巡检任务

`inspection_mission` 包负责按顺序发送多个 `NavigateToPose` Goal。
默认路线包含四个巡检观察点和一个南侧门洞过渡点，避免机器人在门洞边缘
过早转向：

```bash
ros2 launch inspection_mission inspection_mission.launch.py
```

任务控制服务：

```bash
ros2 service call /start_mission std_srvs/srv/Trigger "{}"
ros2 service call /cancel_mission std_srvs/srv/Trigger "{}"
```

航点、重试策略、超时时间和巡检观察位配置在：

```text
src/inspection_mission/config/inspection_waypoints.yaml
```

状态机、启动顺序和导航验证命令详见：

```text
src/inspection_mission/README.md
```

## 巡检抓拍

`inspection_perception` 包提供自定义 `CaptureInspection` 服务。一次抓拍会
获取最新 RGB 图像、CameraInfo、LiDAR 数据和机器人地图位姿：

```bash
ros2 launch inspection_perception inspection_capture.launch.py
ros2 service call /inspection/capture \
  inspection_interfaces/srv/CaptureInspection \
  "{mission_id: manual_test, waypoint_name: manual_point, waypoint_index: 0}"
```

抓拍成功后会在以下目录生成原始 PNG、带检测框的调试图和 JSON 元数据：

```text
~/ros2_data/inspection_capture/
```

节点会拒绝过旧的图像、CameraInfo 或位姿数据，避免把历史图像误认为当前
巡检证据。它还会执行 HSV 红色目标检测，并在 JSON 中记录每个检测框中心、
像素面积、填充率和地图位置估计。

抓拍成功但没有检测到红色目标时，结果会记录：

```text
target_count: 0
```

完整实验步骤和元数据格式详见：

```text
src/inspection_perception/README.md
```

每个检测框中心会根据 CameraInfo 转换为相机射线。射线通过 TF 转换到 LiDAR
坐标系，在 `/scan` 中匹配对应角度的有效回波，最后把 LiDAR 点转换到 `map`。
结果保存在 `map_estimate` 中，包含：

- LiDAR 距离；
- 相机方位角；
- 雷达光束角；
- 目标地图位置。

该位置表示红色目标可见表面的位置，不是目标的三维几何中心。

自动巡检时需要同时启动任务客户端和抓拍节点：

```bash
ros2 launch inspection_perception inspection_capture.launch.py
ros2 launch inspection_mission inspection_mission.launch.py
```

任务客户端会在 `capture_waypoint_names` 列出的每个巡检点调用
`/inspection/capture`。只有抓拍返回 `success=True` 后才继续任务。
抓拍失败会重试抓拍服务，但不会重复已经完成的导航段。门洞过渡点和返航点
默认不生成巡检图片。

## 巡检报告与地图 Marker

结构化抓拍结果使用 `inspection_interfaces` 包：

```text
/inspection/capture_result
inspection_interfaces/msg/InspectionCaptureResult
```

与抓拍节点一起启动巡检报告节点：

```bash
ros2 launch inspection_perception inspection_report.launch.py
```

报告节点会在地图中发布已定位巡检目标的 MarkerArray：

```text
/inspection/target_markers
```

导航 RViz 配置已经包含 `Inspection Targets` 显示项。

报告节点控制服务：

```bash
ros2 service call /inspection/report/reset std_srvs/srv/Trigger "{}"
ros2 service call /inspection/report/save std_srvs/srv/Trigger "{}"
```

## 推荐完整启动顺序

终端 1：Gazebo

```bash
ros2 launch inspection_description gazebo.launch.py rviz:=false
```

终端 2：AMCL 定位

```bash
ros2 launch inspection_description localization.launch.py rviz:=false
```

终端 3：Nav2 导航与 RViz

```bash
ros2 launch inspection_description navigation.launch.py
```

终端 4：巡检抓拍服务

```bash
ros2 launch inspection_perception inspection_capture.launch.py
```

终端 5：巡检报告

```bash
ros2 launch inspection_perception inspection_report.launch.py
```

终端 6：巡检任务

```bash
ros2 launch inspection_mission inspection_mission.launch.py
```

所有终端必须 source 同一个 ROS 2 环境和当前工作区：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=49
```
