cmake_minimum_required(VERSION 3.8)
project(diff_drive_lab)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)

include_directories(include)

add_library(diff_drive_kinematics
  src/diff_drive_kinematics.cpp
)

add_executable(diff_drive_node
  src/diff_drive_node.cpp
)
target_link_libraries(diff_drive_node
  diff_drive_kinematics
)
ament_target_dependencies(diff_drive_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
)

add_executable(dual_lidar_merger_node
  src/dual_lidar_merger_node.cpp
)
ament_target_dependencies(dual_lidar_merger_node
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  message_filters
)

add_executable(logistics_task_manager_node
  src/logistics_task_manager_node.cpp
)
ament_target_dependencies(logistics_task_manager_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  sensor_msgs
  nav2_msgs
  moveit_msgs
  shape_msgs
  gazebo_msgs
  tf2
  tf2_ros
)

add_library(ammr_cargo_attacher_plugin SHARED
  src/ammr_cargo_attacher_plugin.cpp
)
ament_target_dependencies(ammr_cargo_attacher_plugin
  rclcpp
  std_msgs
  gazebo_dev
  gazebo_ros
)

install(TARGETS
  diff_drive_kinematics
  diff_drive_node
  dual_lidar_merger_node
  logistics_task_manager_node
  ammr_cargo_attacher_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  urdf
  launch
  config
  worlds
  maps
  rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()