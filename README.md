# Nav2 Inspection Robot

ROS 2 Jazzy + Gazebo Harmonic indoor inspection robot project.

## Current milestone

The first simulation milestone provides:

- modular Xacro robot description;
- ros2_control-based differential-drive chassis;
- `gz_ros2_control` simulation hardware interface;
- `joint_state_broadcaster` and `diff_drive_controller`;
- `Twist` to `TwistStamped` conversion for the Jazzy diff-drive controller;
- 360-degree 2D LiDAR;
- RGB camera and CameraInfo;
- indoor world with rooms, corridor, doors, obstacles, and three targets;
- YAML-based `ros_gz_bridge` configuration;
- robot_state_publisher and RViz visualization.

SLAM and Nav2 will be added after the TF and sensor baseline is verified.

## Chassis control architecture

```text
/cmd_vel [geometry_msgs/msg/Twist]
    ↓ twist_stamper
/cmd_vel_stamped [geometry_msgs/msg/TwistStamped]
    ↓
diff_drive_controller
    ↓ ros2_control command interfaces
controller_manager
    ↓
gz_ros2_control/GazeboSimSystem
    ↓
Gazebo wheel joints and physics
```

Feedback:

```text
Gazebo joint states
    ↓ gz_ros2_control
ros2_control state interfaces
    ├── joint_state_broadcaster → /joint_states
    └── diff_drive_controller → /odom and odom → base_footprint
```

## Packages

```text
src/
└── inspection_description
    ├── config/
    ├── launch/
    ├── rviz/
    ├── urdf/
    └── worlds/
```

## Build

```bash
cd ~/project/nav2_inspection_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run simulation

```bash
ros2 launch inspection_description gazebo.launch.py
```

Run without RViz:

```bash
ros2 launch inspection_description gazebo.launch.py rviz:=false
```

Display the URDF without Gazebo:

```bash
ros2 launch inspection_description display_robot.launch.py
```

## Expected TF chain before SLAM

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

`map -> odom` is intentionally absent until SLAM or AMCL is running.

## Key topics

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

The Gazebo bridge only transports `/clock`, `/scan`, and camera topics after the
ros2_control migration. Chassis commands, odometry, joint states, and odometry TF
are no longer bridged through `ros_gz_bridge`.

## SLAM mapping

Start the simulation first, then launch online asynchronous SLAM:

```bash
ros2 launch inspection_description slam_mapping.launch.py
```

The mapping node publishes:

```text
/map
map -> odom
```

Save the current occupancy grid:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/project/nav2_inspection_ws/src/inspection_description/maps/inspection_map
```

The versioned project map is stored at:

```text
src/inspection_description/maps/inspection_map.pgm
src/inspection_description/maps/inspection_map.yaml
```

Gazebo also publishes a simulation-only ground-truth model pose on
`/ground_truth/model_pose` for evaluation and automated mapping routes. This
topic is not part of TF and must never be used as a navigation input.

## AMCL localization

Start Gazebo first, then load the fixed map and AMCL:

```bash
ros2 launch inspection_description localization.launch.py
```

The default map is `maps/my_first_map.yaml`. Select another map with:

```bash
ros2 launch inspection_description localization.launch.py \
  map:=/absolute/path/to/map.yaml
```

Do not run `slam_mapping.launch.py` at the same time. Both AMCL and
slam_toolbox publish `map -> odom`.

Initial localization can be supplied from RViz with `2D Pose Estimate`.
The simulation parameter file also uses the known initial pose `(0, 0, 0)` for
repeatable tests.

Useful checks:

```bash
ros2 topic echo /amcl_pose --once
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map odom \
  --ros-args -p use_sim_time:=true
```

## Controller validation

```bash
ros2 control list_controllers
ros2 topic info /joint_states --verbose
ros2 topic info /odom --verbose
ros2 topic info /cmd_vel_stamped --verbose
```

Expected controllers:

```text
joint_state_broadcaster    active
diff_drive_controller      active
```

## Sensor frame validation

```bash
ros2 topic echo /scan --once --field header.frame_id
ros2 topic echo /camera/image_raw --once --field header.frame_id
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_link lidar_link
ros2 run tf2_tools view_frames
```

Expected sensor frames:

```text
/scan              -> lidar_link
/camera/image_raw  -> camera_optical_frame
```
