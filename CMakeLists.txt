cmake_minimum_required(VERSION 3.8)
project(fanuc_pilz)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

add_executable(fanuc_pilz_node src/fanuc_pilz_node.cpp)

ament_target_dependencies(fanuc_pilz_node
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  moveit_msgs
)

install(TARGETS fanuc_pilz_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config scripts
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
