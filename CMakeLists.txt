cmake_minimum_required(VERSION 3.16)
project(kinova_pick_place)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# C++ pick-and-place node is added in a later milestone.

# Install resource directories (launch files, Gazebo models/worlds, params)
install(DIRECTORY launch worlds config
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

ament_package()
