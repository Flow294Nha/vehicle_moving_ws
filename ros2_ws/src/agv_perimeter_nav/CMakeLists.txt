cmake_minimum_required(VERSION 3.8)
project(agv_perimeter_nav)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch maps models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/perimeter_task.py
  scripts/perimeter_mission_client.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/perimeter_core.py scripts/localization_quality.py DESTINATION lib/${PROJECT_NAME})
ament_package()
