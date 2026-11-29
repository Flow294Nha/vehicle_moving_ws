cmake_minimum_required(VERSION 3.8)
project(robot_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(steering_servo_plugin SHARED
  src/steering_servo_plugin.cpp
)
ament_target_dependencies(steering_servo_plugin
  gazebo_dev
  gazebo_ros
  geometry_msgs
  rclcpp
  std_msgs
)

add_library(planar_pose_lock SHARED
  src/planar_pose_lock.cpp
)
ament_target_dependencies(planar_pose_lock
  gazebo_dev
  gazebo_ros
)

install(
  DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/sim_chassis_driver.py
    scripts/episode_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS steering_servo_plugin planar_pose_lock
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package()
