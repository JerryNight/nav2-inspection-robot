# Nav2 Inspection Robot

ROS 2 Jazzy + Gazebo Harmonic indoor inspection robot project.

## Current milestone

The first simulation milestone provides:

- modular Xacro robot description;
- differential-drive Gazebo model;
- 360-degree 2D LiDAR;
- RGB camera and CameraInfo;
- indoor world with rooms, corridor, doors, obstacles, and three targets;
- YAML-based `ros_gz_bridge` configuration;
- robot_state_publisher and RViz visualization.

SLAM and Nav2 will be added after the TF and sensor baseline is verified.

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
/odom
/scan
/camera/image_raw
/camera/camera_info
/joint_states
/tf
/tf_static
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
