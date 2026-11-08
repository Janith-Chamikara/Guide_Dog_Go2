cmake_minimum_required(VERSION 3.8)
project(guide_dog_sim_worlds)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds maps actors launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/build_world_map scripts/fetch_world_assets DESTINATION lib/${PROJECT_NAME})

# source install/setup.bash adds the fetched assets to GZ_SIM_RESOURCE_PATH
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/guide_dog_sim_worlds_assets.sh.in")

ament_package()
