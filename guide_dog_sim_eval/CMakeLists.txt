cmake_minimum_required(VERSION 3.8)
project(guide_dog_sim_eval)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
# Gazebo Harmonic through the ROS vendor packages, the same build `gz sim` runs
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

# World system that moves the people and the LiDAR rig along timed paths
add_library(guide_dog_trajectory_mover SHARED src/trajectory_mover.cpp)
target_link_libraries(guide_dog_trajectory_mover
  gz-sim::gz-sim
  gz-plugin::register)
install(TARGETS guide_dog_trajectory_mover LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/gen_worlds
  scripts/run_sim
  scripts/run_batch
  scripts/sim_eval_node
  scripts/evaluate
  scripts/aggregate
  scripts/build_map
  scripts/export_results
  scripts/fetch_assets
  scripts/gen_host_trials
  scripts/run_host_trial
  scripts/run_host_batch
  scripts/host_sim_node
  scripts/host_report
  scripts/export_host_results
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config data asset_tools DESTINATION share/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
