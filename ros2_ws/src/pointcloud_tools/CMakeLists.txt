cmake_minimum_required(VERSION 3.8)
project(pointcloud_tools)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS io)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

add_executable(pcd_publisher_node
  src/pcd_publisher_node.cpp
)

ament_target_dependencies(pcd_publisher_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(pcd_publisher_node
  ${PCL_LIBRARIES}
)

install(TARGETS pcd_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/extract_bag_frame.py scripts/capture_cloud_snapshot.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
