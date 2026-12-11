# inspection_mission

这个包实现 Nav2 上层的顺序巡检任务，不负责规划、控制或避障。

## 分层关系

```text
waypoint_mission_node
    选择下一个巡检点
        ↓ NavigateToPose Action
Nav2 BT Navigator
    执行行为树、调用规划器/控制器/恢复行为
        ↓ /cmd_vel
diff_drive_controller
    把速度转换成轮速
        ↓ ros2_control
Gazebo 差速底盘
```

任务层决定“下一步去哪里”，并在指定巡检点调用 `/inspection/capture`
保存图像和位姿。路径怎么规划、哪里需要减速、遇到障碍怎样恢复，都由 Nav2
服务端负责。这样任务逻辑、视觉数据采集与导航算法保持解耦。

## 状态机

```text
WAITING_FOR_START
    ↓
WAITING_FOR_SERVER
    ↓
SENDING_GOAL → NAVIGATING
    ├── SUCCEEDED
    │   ├── 巡检点 → WAITING_FOR_CAPTURE → CAPTURING → 下一个 Goal
    │   └── 普通路径点 → WAITING_NEXT → 下一个 Goal
    ├── ABORTED / UNKNOWN / 意外 CANCELED → WAITING_RETRY
    ├── 用户取消 / Goal 超时 → CANCELING → CANCELED
    └── 重试耗尽 → FAILED
```

每个航点都会单独创建 `NavigateToPose` Goal。客户端收到当前 Goal 的 Result
后才发送下一个航点，因此是有序巡检，而不是一次“并发发送一堆目标”。

对于 `capture_waypoint_names` 中的巡检点，导航成功后还要调用
`/inspection/capture`。只有抓拍响应 `success=True`，任务才继续；抓拍失败会
单独重试，不会让机器人重新走一遍导航路径。

## 航点配置

配置文件：

```text
config/inspection_waypoints.yaml
```

一个航点由以下参数组成：

```yaml
waypoint_names: [inspect_north_west]
waypoint_x: [-3.50]
waypoint_y: [2.25]
waypoint_yaw: [1.5708]
```

`waypoint_yaw` 使用弧度。地图中 0 rad 朝 +X，正 yaw 朝 +Y。默认巡检位是
房间中的安全观察位，不是红色目标实体的中心，避免 Goal 落入碰撞体。

默认路线在西南房间和原点之间额外放置了 `exit_south_door`。它位于门洞中间，
作用是让机器人先直行离开房间，再转向走廊。若省略这个过渡点，控制器可能贴着
门洞墙角提前转弯，`collision_monitor` 会因安全区内出现障碍而停车。

## 启动顺序

终端 1：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash

ros2 launch inspection_description gazebo.launch.py
```

终端 2：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash

ros2 launch inspection_description localization.launch.py
```

终端 3：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash

ros2 launch inspection_description navigation.launch.py
```

确认所有生命周期节点进入 active：

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
```

终端 4 启动任务层：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash

ros2 launch inspection_mission inspection_mission.launch.py
```

自动抓拍还要求抓拍节点同时运行：

```bash
ros2 launch inspection_perception inspection_capture.launch.py
```

## 实验顺序

第一次实验不要直接跑四个航点。先验证单个 Nav2 Goal：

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

这一步验证：

- AMCL 是否发布正确的 `map → odom`；
- 全局 Costmap 是否允许通过门洞；
- NavFn 是否产生路径；
- RPP 是否发布速度；
- 速度平滑器和碰撞监控是否允许命令到达底盘。

单点导航成功后再启动多航点任务。如果单点失败，先不要调整任务层重试参数，
应优先检查 TF、Costmap、规划和控制器日志。

## 人工启动与取消

如果启动参数为：

```bash
ros2 launch inspection_mission inspection_mission.launch.py \
  auto_start:=false
```

则人工启动：

```bash
ros2 service call /start_mission std_srvs/srv/Trigger "{}"
```

取消任务：

```bash
ros2 service call /cancel_mission std_srvs/srv/Trigger "{}"
```

取消服务会区分两种阶段：

- 已发送 Goal：调用 Nav2 的 Action Cancel；
- 还在等待 Server、航点间隔或重试间隔：直接结束本地任务。

## 导航验证命令

查看 Action、规划路径和坐标变换：

```bash
ros2 action list
ros2 topic echo /plan --once
ros2 run tf2_ros tf2_echo map base_link \
  --ros-args -p use_sim_time:=true
```

验证速度链：

```bash
ros2 topic info /cmd_vel_nav --verbose
ros2 topic info /cmd_vel_smoothed --verbose
ros2 topic info /cmd_vel --verbose
```

预期：

```text
controller_server / behavior_server → /cmd_vel_nav
/cmd_vel_nav → velocity_smoother
velocity_smoother → /cmd_vel_smoothed
/cmd_vel_smoothed → collision_monitor
collision_monitor → /cmd_vel
/cmd_vel → twist_stamper
```

检查 AMCL 和车辆实际位置：

```bash
ros2 topic echo /amcl_pose --once
gz model -m inspection_robot -p
```

`/ground_truth/model_pose` 只能用于仿真误差评估，不能输入定位或导航。

## 参数解释

- `retry_count`：失败后的额外重试次数。1 表示首次加一次重试。
- `retry_delay_sec`：失败后等待多久再发送。
- `waypoint_delay_sec`：到达一个航点后停留多久。后续可在这里执行拍照。
- `mission_start_delay_sec`：启动后等待 Nav2 与 TF 稳定。
- `goal_timeout_sec`：单个 Goal 的最长等待时间。
- `cancel_timeout_sec`：发出取消后等待 CANCELED Result 的上限。
- `feedback_log_period_sec`：Feedback 日志节流，避免 WSL 被高频日志拖慢。
- `behavior_tree`：为空时使用 Nav2 默认行为树；高级实验可替换 XML。
