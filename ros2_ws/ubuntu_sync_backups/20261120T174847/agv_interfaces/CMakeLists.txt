cmake_minimum_required(VERSION 3.8)
project(agv_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AlignmentTarget.msg"
  "msg/DriveCommand.msg"
  "msg/MotionControlState.msg"
  "msg/MotionCommand.msg"
  "action/RunMission.action"
  "action/AlignToPose.action"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(interface_contract test/test_interface_contract.py
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py"
    APPEND_LIBRARY_DIRS
      "${CMAKE_CURRENT_BINARY_DIR}"
      "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py/${PROJECT_NAME}"
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
