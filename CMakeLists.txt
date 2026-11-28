cmake_minimum_required(VERSION 3.8)
project(drone_search_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Install Gazebo world files
install(
  DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

# Install Gazebo models
install(
  DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

# Install Python nodes
install(
  PROGRAMS
    scripts/communication_status.py
    scripts/communication_monitor.py
    scripts/ground_station_heartbeat.py
    scripts/uwb_range.py
    scripts/co2_sensor.py
    scripts/mimo_radar.py
    scripts/imu_relay.py
    scripts/lidar_relay.py
    scripts/rgb_camera_relay.py
    scripts/thermal_camera_relay.py
    scripts/odometry_relay.py
    scripts/flight_interface.py
    scripts/bcd_rap_autonomy.py
    scripts/safety_manager.py
    scripts/safety_command_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
