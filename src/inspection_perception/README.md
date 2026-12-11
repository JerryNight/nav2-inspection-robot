# inspection_perception

当前阶段实现“巡检证据采集 + 红色目标检测 + LiDAR 二维定位”。

节点：

```text
inspection_capture_node
```

服务：

```text
/inspection/capture  inspection_interfaces/srv/CaptureInspection
```

结构化结果话题：

```text
/inspection/capture_result
inspection_interfaces/msg/InspectionCaptureResult
```

报告节点还会发布：

```text
/inspection/target_markers
visualization_msgs/msg/MarkerArray
```

服务调用成功时，会在输出目录生成三个文件：

```text
capture_000001_<sec>_<nanosec>.png
capture_000001_<sec>_<nanosec>_debug.png
capture_000001_<sec>_<nanosec>.json
```

原始 PNG 用于保留真实证据，`_debug.png` 只用于人工检查检测框。

## 节点做了什么

节点持续缓存三类数据：

```text
/camera/image_raw    最新 RGB 图像
/camera/camera_info  相机内参
map -> base_link     拍照时刻的机器人位姿
```

服务被调用时，节点执行以下检查：

1. 是否已经收到图像；
2. 图像和 CameraInfo 是否超过最大数据年龄；
3. 配置要求的数据是否齐全；
4. 能否按图像时间戳查询到 `map -> base_link` TF；
5. `cv_bridge` 能否把 Gazebo 图像转换成 OpenCV BGR8；
6. 输出目录能否创建。

检查通过后，节点执行 HSV 红色目标检测，保存原始图和调试图，并把图像
时间戳、frame_id、相机内参、机器人位姿、目标数量、边界框、中心点和像素
面积写入 JSON。

## 红色目标检测

HSV 中的红色跨越色相 0 和 180 两端，因此算法使用两个区间：

```text
H: 0~10
H: 170~180
```

随后执行：

1. 饱和度与亮度阈值过滤；
2. 形态学开运算去除小噪点；
3. 形态学闭运算填补目标内部孔洞；
4. 提取外轮廓；
5. 按最小面积和矩形填充率过滤；
6. 按面积从大到小排序。

没有检测到目标时，服务仍然成功，因为图像证据已经保存；JSON 会记录：

```json
"target_count": 0
```

如果把“目标缺失”视为巡检失败，应在任务层根据 `target_count` 做业务判断，
不要把“图像保存失败”和“没有看到目标”混为一谈。

## 为什么必须检查数据年龄

如果相机中途断开，节点内存中仍然保留最后一帧。仅判断“图像指针非空”会把
几十分钟前的旧图误认为当前巡检图像，因此必须同时检查数据从接收到现在已经
过去多久。

当前默认要求：

```text
图像年龄       <= 2.0 s
CameraInfo年龄 <= 2.0 s
```

## 为什么记录 CameraInfo 和位姿

仅保存一张图片，无法回答：

```text
图片是在哪个地图位置拍摄的？
相机当时朝向哪里？
目标像素对应哪个三维方向？
相机焦距和光心是多少？
```

JSON 元数据让图像能够和地图、机器人位姿及后续检测结果建立关联。

## 手工实验顺序

终端一启动 Gazebo：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=49

ros2 launch inspection_description gazebo.launch.py rviz:=false
```

终端二启动定位，因为抓拍要求 `map -> base_link` TF：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=49

ros2 launch inspection_description localization.launch.py rviz:=false
```

检查相机和定位数据：

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /camera/image_raw --once --field header
ros2 topic echo /camera/camera_info --once --field k
ros2 run tf2_ros tf2_echo map base_link \
  --ros-args -p use_sim_time:=true
```

终端三启动抓拍节点：

```bash
source /opt/ros/jazzy/setup.bash
source ~/project/nav2_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=49

ros2 launch inspection_perception inspection_capture.launch.py
```

可以先查看实时图像：

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

调用抓拍服务：

```bash
ros2 service call /inspection/capture \
  inspection_interfaces/srv/CaptureInspection \
  "{mission_id: manual_test, waypoint_name: manual_point, waypoint_index: 0}"
```

预期响应：

```text
success=True
message='Saved image=... annotated=... red_targets=... metadata=...'
```

检查输出：

```bash
ls -lh ~/ros2_data/inspection_capture
python3 -m json.tool \
  ~/ros2_data/inspection_capture/<文件名>.json
```

打开 `_debug.png`，应看到绿色矩形、中心点和 `red_1` 标签。
在 JSON 的 `red_detection.targets` 中重点检查：

```text
bounding_box
center
area_px
fill_ratio
```

如果现场光照变化导致漏检，应优先调整 `hsv_saturation_min`、
`hsv_value_min`、`min_red_area_px`，一次只修改一个参数并保留失败样本。

## 从像素位置到地图位置

检测框中心只有二维像素坐标，不能直接得到距离。当前算法采用：

```text
检测框中心像素
→ CameraInfo 计算相机射线
→ TF 转到 LiDAR 坐标系
→ 在相同方位寻找 /scan 有效回波
→ 回波距离 × 方向得到 LiDAR 平面上的点
→ TF 转到 map
```

像素到相机射线的公式为：

```text
x_camera = (u - cx) / fx
y_camera = (v - cy) / fy
z_camera = 1
```

其中 `u、v` 是检测框中心，`fx、fy、cx、cy` 来自 CameraInfo。

一个成功融合的目标会记录：

```json
"map_estimate": {
  "status": "ok",
  "range_m": 1.9,
  "camera_bearing_rad": -0.001,
  "lidar_beam_angle_rad": 0.0,
  "position": {
    "x": 2.0,
    "y": 0.0,
    "z": 0.1
  }
}
```

如果没有可用回波或 TF 不完整，抓拍仍然成功，但对应目标会记录失败原因：

```text
no_valid_lidar_return
camera_bearing_outside_lidar_fov
camera_to_lidar_tf_failed
lidar_to_map_tf_failed
```

LiDAR 得到的是红色目标“可见表面”的位置，不是物体几何中心。当前车辆使用
单线二维 LiDAR，因此该结果主要提供目标在地图中的 `x、y`，不提供完整的三维
尺寸或目标中心高度。

## 失败路径实验

在 Gazebo 已停止的情况下启动抓拍节点，然后调用服务：

```bash
ros2 service call /inspection/capture \
  inspection_interfaces/srv/CaptureInspection \
  "{mission_id: failure_test, waypoint_name: test, waypoint_index: 0}"
```

预期：

```text
success=False
message='No fresh camera image received'
```

该类失败是正确行为：没有当前图像时，不应生成巡检证据文件。

## 巡检汇总报告与 RViz 目标

报告节点：

```bash
ros2 launch inspection_perception inspection_report.launch.py \
  output_directory:=$HOME/ros2_data/inspection_reports
```

每次收到成功的 `InspectionCaptureResult`，报告节点会：

1. 保存本次任务的抓拍记录；
2. 把所有有效 `map_estimate.position` 发布为红色球体和文字标签；
3. 在导航 RViz 的 `Inspection Targets` 显示中可视化。

开始一轮新实验前清空报告状态：

```bash
ros2 service call /inspection/report/reset std_srvs/srv/Trigger "{}"
```

巡检结束后保存汇总报告：

```bash
ros2 service call /inspection/report/save std_srvs/srv/Trigger "{}"
```

响应的 `message` 是报告文件的绝对路径。报告包含：

```text
mission_id
waypoint_name
waypoint_index
robot_position
证据图像路径
目标图像中心
目标地图位置
雷达距离与融合状态
```
