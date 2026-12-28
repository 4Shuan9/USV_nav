cmake_minimum_required(VERSION 3.8)
project(usv_sim)

find_package(ament_cmake REQUIRED)

find_package(gz-sim8 REQUIRED)
add_library(usv_thruster_response SHARED src/ThrusterResponse.cc)
target_compile_features(usv_thruster_response PRIVATE cxx_std_17)
target_link_libraries(usv_thruster_response PRIVATE gz-sim8::gz-sim8)
install(TARGETS usv_thruster_response LIBRARY DESTINATION lib)

add_library(usv_patrol SHARED src/Patrol.cc)
target_compile_features(usv_patrol PRIVATE cxx_std_17)
target_link_libraries(usv_patrol PRIVATE gz-sim8::gz-sim8)
install(TARGETS usv_patrol LIBRARY DESTINATION lib)

# Keep Gazebo assets at the repository root, alongside ros2_ws.
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/blueboat_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/catamaran_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/monohull_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/port_watercraft"
  DESTINATION share/${PROJECT_NAME}/models)
set(port_dock "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/port_wooden_dock")
if(EXISTS "${port_dock}/meshes/complete.obj" AND EXISTS "${port_dock}/meshes/complete.mtl")
  install(DIRECTORY "${port_dock}" DESTINATION share/${PROJECT_NAME}/models PATTERN ".gitignore" EXCLUDE)
endif()
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/worlds"
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/port_px4_io.py scripts/port_traffic.py scripts/sensor_frames.py scripts/velocity_control.py scripts/control_demo.py scripts/nav_mission.py DESTINATION lib/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/models.dsv.in")
ament_package()
