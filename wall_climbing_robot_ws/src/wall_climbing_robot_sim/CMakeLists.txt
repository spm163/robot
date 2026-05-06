cmake_minimum_required(VERSION 3.8)
project(wall_climbing_robot_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(s_path_generator src/s_path_generator.cpp)
ament_target_dependencies(s_path_generator
  ament_index_cpp
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  visualization_msgs
)

add_executable(waypoint_follower src/waypoint_follower.cpp)
ament_target_dependencies(waypoint_follower
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  tf2_geometry_msgs
)

add_executable(wheel_odom_node src/wheel_odom_node.cpp)
ament_target_dependencies(wheel_odom_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)

add_executable(path_recorder src/path_recorder.cpp)
ament_target_dependencies(path_recorder
  ament_index_cpp
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  tf2_geometry_msgs
)

add_executable(result_plotter src/result_plotter.cpp)
ament_target_dependencies(result_plotter
  ament_index_cpp
  rclcpp
)

install(
  TARGETS
    s_path_generator
    waypoint_follower
    wheel_odom_node
    path_recorder
    result_plotter
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/obstacle_aware_path_planner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME obstacle_aware_path_planner
)

install(
  DIRECTORY
    launch
    urdf
    worlds
    config
    scripts
    data
    results
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
