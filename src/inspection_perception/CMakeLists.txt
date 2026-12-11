cmake_minimum_required(VERSION 3.8)
project(inspection_perception)

# 开启常见编译警告，尽早发现未使用变量、类型不匹配和接口误用。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(inspection_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# inspection_capture_node 是一个 Trigger 服务端。
# 服务被调用时，它把最新相机图像保存为 PNG，并同步记录 CameraInfo、
# AMCL 位姿、ROS 时间戳和图像坐标帧。
add_executable(inspection_capture_node
  src/inspection_capture_node.cpp
)

# std::filesystem 和时间工具要求 C++17。
target_compile_features(inspection_capture_node PUBLIC cxx_std_17)

ament_target_dependencies(
  inspection_capture_node
  rclcpp
  cv_bridge
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  std_srvs
  inspection_interfaces
)

# OpenCV 是系统库，不在 ROS 的 ament_target_dependencies 中直接声明。
target_include_directories(inspection_capture_node SYSTEM PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(inspection_capture_node
  ${OpenCV_LIBRARIES}
)

add_executable(inspection_report_node
  src/inspection_report_node.cpp
)
target_compile_features(inspection_report_node PUBLIC cxx_std_17)
ament_target_dependencies(
  inspection_report_node
  rclcpp
  std_srvs
  inspection_interfaces
  visualization_msgs
)

# ros2 run inspection_perception inspection_capture_node
install(
  TARGETS inspection_capture_node inspection_report_node
  DESTINATION lib/${PROJECT_NAME}
)

# 参数和 Launch 文件安装到 share，和源码目录解耦。
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
