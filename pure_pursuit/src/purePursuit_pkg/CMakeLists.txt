cmake_minimum_required(VERSION 3.8)
project(purePursuit_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies explicitly
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)

# Include Cpp headers and Eigen3
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# Pure pursuit executable
add_executable(pure_pursuit src/pure_pursuit.cpp)
ament_target_dependencies(pure_pursuit
  rclcpp
  geometry_msgs
  ackermann_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  tf2_ros
  tf2
  eigen3_cmake_module
  Eigen3
)

# Waypoint visualizer executable
add_executable(waypoint_visualizer src/waypoint_visualizer.cpp)
ament_target_dependencies(waypoint_visualizer
  rclcpp
  geometry_msgs
  std_msgs
  visualization_msgs
  eigen3_cmake_module
  Eigen3
)

# Install Cpp executables
install(TARGETS
  pure_pursuit
  waypoint_visualizer
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch and config folders only if they exist
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
  )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
  )
endif()

ament_package()
