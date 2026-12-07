cmake_minimum_required(VERSION 3.16)
project(kinova_pick_place)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# C++ pick-and-place node is added in the next milestone.

# Python helper: adds table + object to the MoveIt planning scene
install(PROGRAMS scripts/add_planning_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

# Launch files, Gazebo world, robot description wrapper, parameters
install(DIRECTORY launch worlds urdf config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
