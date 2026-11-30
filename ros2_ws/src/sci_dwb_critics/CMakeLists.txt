cmake_minimum_required(VERSION 3.8)
project(sci_dwb_critics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sci_dwb_msgs REQUIRED)

set(dependencies
  rclcpp
  rclcpp_lifecycle
  pluginlib
  dwb_core
  dwb_msgs
  nav_2d_msgs
  nav2_costmap_2d
  nav2_util
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  sci_dwb_msgs
)

add_library(${PROJECT_NAME} SHARED
  src/spatiotemporal_obstacle_critic.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})

pluginlib_export_plugin_description_file(dwb_core sci_dwb_critics_plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES sci_dwb_critics_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(dwb_plugins REQUIRED)

  ament_add_gtest(test_spatiotemporal_critic
    test/test_spatiotemporal_critic.cpp
  )
  if(TARGET test_spatiotemporal_critic)
    target_link_libraries(test_spatiotemporal_critic ${PROJECT_NAME})
    ament_target_dependencies(test_spatiotemporal_critic
      ${dependencies}
      dwb_plugins
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})
ament_package()
