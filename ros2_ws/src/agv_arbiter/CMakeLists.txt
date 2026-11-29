cmake_minimum_required(VERSION 3.8)
project(agv_arbiter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(agv_interfaces REQUIRED)

add_library(agv_arbiter_core
  src/command_validator.cpp
  src/command_limiter.cpp
  src/command_switcher.cpp
)
target_include_directories(agv_arbiter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(agv_arbiter_core
  rclcpp
  agv_interfaces
)

add_executable(arbiter_node src/arbiter_node.cpp)
target_include_directories(arbiter_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(arbiter_node
  rclcpp
  agv_interfaces
)
target_link_libraries(arbiter_node agv_arbiter_core)

install(TARGETS arbiter_node agv_arbiter_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_validator test/test_command_validator.cpp)
  ament_target_dependencies(test_command_validator agv_interfaces)
  target_link_libraries(test_command_validator agv_arbiter_core)
endif()

ament_package()
