cmake_minimum_required(VERSION 3.16)
project(kinova_pick_place)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Pick-and-place node (MoveGroupInterface)
add_executable(pick_place_node src/pick_place_node.cpp)
target_compile_features(pick_place_node PUBLIC cxx_std_17)
ament_target_dependencies(pick_place_node
  rclcpp rclcpp_action moveit_ros_planning_interface moveit_core
  control_msgs geometry_msgs std_msgs sensor_msgs tf2_geometry_msgs)
install(TARGETS pick_place_node DESTINATION lib/${PROJECT_NAME})

# Python helper: adds table + object to the MoveIt planning scene
install(PROGRAMS scripts/add_planning_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

# Launch files, Gazebo world, robot description wrapper, parameters
install(DIRECTORY launch worlds urdf config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
