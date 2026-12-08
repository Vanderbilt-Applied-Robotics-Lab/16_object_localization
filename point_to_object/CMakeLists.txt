cmake_minimum_required(VERSION 3.8)
project(point_to_object)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(std_msgs REQUIRED)

## INCLUDE(S)
include_directories(include)

# executables
add_executable(point_to_object src/point_to_object.cpp)

# dependencies
ament_target_dependencies(point_to_object
  rclcpp
  OpenCV
  ament_index_cpp
  kdl_parser
  moveit_ros_planning_interface
  std_msgs
)

install(
  DIRECTORY images
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS point_to_object
  DESTINATION lib/${PROJECT_NAME})

ament_package()

