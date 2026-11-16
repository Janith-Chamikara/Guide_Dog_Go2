cmake_minimum_required(VERSION 3.8)
project(guide_dog_host)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(yasmin REQUIRED)
find_package(yasmin_ros REQUIRED)
find_package(yasmin_viewer REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(guide_dog_interfaces REQUIRED)
find_package(unitree_api REQUIRED)
find_package(unitree_go REQUIRED)

include_directories(include)

# The FSM: the node and helpers shared by the states, then one file per state
add_executable(host_fsm
  src/host_fsm.cpp
  src/track_watcher.cpp
  src/heading_controller.cpp
  src/person_camera.cpp
  src/ignore_list.cpp
  src/nav_goal.cpp
  src/paw_wave.cpp
  src/states/idle_state.cpp
  src/states/station_state.cpp
  src/states/watch_state.cpp
  src/states/orient_state.cpp
  src/states/approach_state.cpp
  src/states/align_state.cpp
  src/states/identify_state.cpp
  src/states/decline_state.cpp
  src/states/greet_state.cpp
  src/states/guide_state.cpp
  src/states/wait_for_person_state.cpp
  src/states/arrive_state.cpp
)

ament_target_dependencies(host_fsm
  rclcpp
  rclcpp_action
  yasmin
  yasmin_ros
  nav2_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  guide_dog_interfaces
  unitree_api
  unitree_go
)

target_link_libraries(host_fsm yasmin_viewer::yasmin_viewer)

install(TARGETS
  host_fsm
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # No copyright headers yet (as guide_dog_mission); cpplint off, as in the
  # other guide_dog C++ packages
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
