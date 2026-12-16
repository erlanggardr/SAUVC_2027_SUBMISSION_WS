cmake_minimum_required(VERSION 3.16)
project(banyu_submission)
find_package(ament_cmake REQUIRED)
foreach(dep rclcpp mavros_msgs sensor_msgs geometry_msgs std_msgs std_srvs)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(mission_controller src/mission_controller.cpp)
target_compile_features(mission_controller PRIVATE cxx_std_17)
ament_target_dependencies(mission_controller rclcpp mavros_msgs sensor_msgs geometry_msgs std_msgs std_srvs)
install(TARGETS mission_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# Install the telemetry-only preflight executable and its shared helper.
install(PROGRAMS
  ../../scripts/preflight.py
  ../../scripts/configure_depth_stream.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
