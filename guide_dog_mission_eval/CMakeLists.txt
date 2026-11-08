cmake_minimum_required(VERSION 3.8)
project(guide_dog_mission_eval)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/mission_recorder
  scripts/run_missions
  scripts/evaluate_run
  scripts/mission_report
  scripts/export_mission_results
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
