cmake_minimum_required(VERSION 3.8)
project(coordinate_manager)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml-cpp REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(coordinate_manager_core
  src/frame_profile.cpp
  src/transform_utils.cpp
)
target_include_directories(coordinate_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(coordinate_manager_core
  geometry_msgs
  tf2
  urdf
)
target_link_libraries(coordinate_manager_core yaml-cpp)

add_executable(frame_manager
  src/frame_manager.cpp
)
target_include_directories(frame_manager PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(frame_manager
  diagnostic_msgs
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_msgs
  tf2_ros
  urdf
)
target_link_libraries(frame_manager coordinate_manager_core)

install(
  TARGETS frame_manager
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_coordinate_manager
    test/test_coordinate_manager.cpp
  )
  target_include_directories(test_coordinate_manager PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_definitions(test_coordinate_manager PRIVATE
    TEST_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/agv1_frames.yaml"
    TEST_AGV2_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/agv2_frames.yaml"
  )
  target_link_libraries(test_coordinate_manager
    coordinate_manager_core
  )
endif()

ament_package()
