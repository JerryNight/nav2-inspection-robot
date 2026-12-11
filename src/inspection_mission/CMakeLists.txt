cmake_minimum_required(VERSION 3.8)
project(inspection_mission)

# 本项目使用 ROS 2 的标准 C++ 编译器选项：
# -Wall       显示常见警告；
# -Wextra    显示额外警告；
# -Wpedantic 检查不符合语言标准的写法。
# 将警告当作构建反馈，而不是等到运行时才发现类型、未使用变量等问题。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(inspection_interfaces REQUIRED)

# 可执行程序名称会直接用于：
# ros2 run inspection_mission waypoint_mission_node
add_executable(waypoint_mission_node
  src/waypoint_mission_node.cpp
)

# 节点中使用了结构化绑定、std::optional 等 C++17 能力。
target_compile_features(waypoint_mission_node PUBLIC cxx_std_17)

# 将头文件查找路径、链接库和编译参数一次配置好。
# rclcpp_action 负责客户端；nav2_msgs 提供 NavigateToPose 接口类型。
ament_target_dependencies(
  waypoint_mission_node
  rclcpp
  rclcpp_action
  builtin_interfaces
  geometry_msgs
  nav2_msgs
  std_srvs
  inspection_interfaces
)

# ROS 2 可执行文件安装到 lib/<包名>，
# 这样 ros2 run 才能通过包名找到它。
install(
  TARGETS waypoint_mission_node
  DESTINATION lib/${PROJECT_NAME}
)

# YAML 参数和 Launch 文件属于运行资源，安装到包的 share 目录。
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
