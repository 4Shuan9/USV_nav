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

find_package(gz-sensors8 REQUIRED COMPONENTS magnetometer)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(usv_magnetometer SHARED src/MagnetometerSystem.cc)
target_compile_features(usv_magnetometer PRIVATE cxx_std_17)
target_link_libraries(usv_magnetometer PRIVATE gz-sim8::gz-sim8 gz-sensors8::magnetometer gz-plugin2::register)
install(TARGETS usv_magnetometer LIBRARY DESTINATION lib)

# Keep Gazebo assets at the repository root, alongside ros2_ws.
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/blueboat_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/catamaran_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/monohull_750"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/models/port_watercraft"
  DESTINATION share/${PROJECT_NAME}/models)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../sim/worlds"
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config rviz2 DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES scripts/basin.py scripts/port_sitl.py scripts/sensors.py scripts/navigation.py
  DESTINATION share/${PROJECT_NAME}/scripts)
install(PROGRAMS
  scripts/port_odom.py
  scripts/port_rf2o.py
  scripts/port_ready.py
  scripts/port_px4_io.py
  scripts/port_traffic.py
  scripts/sensor_frames.py
  DESTINATION lib/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/models.dsv.in")
ament_package()
