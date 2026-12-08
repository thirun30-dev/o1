cmake_minimum_required(VERSION 3.8)

project(optimus_bot)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
  )
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MapOperation.srv"
  "srv/SetMode.srv"
  "srv/NavigateToPose.srv"
  "srv/SetInitialPose.srv"
)

# ============================================================
# Optimus differential-drive kinematics / odometry node
#
# This replaces diff_drive_controller/DiffDriveController - see project
# architecture decision to keep wheel-command kinematics owned by
# Optimus rather than a canned ros2_control controller.
# ============================================================

add_executable(optimus_drivetrain_node
  src/drivetrain_node.cpp
)

target_include_directories(optimus_drivetrain_node
  PRIVATE
    include
)

target_compile_features(optimus_drivetrain_node
  PUBLIC
    cxx_std_17
)

ament_target_dependencies(optimus_drivetrain_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

install(
  TARGETS
    optimus_drivetrain_node
  DESTINATION
    lib/${PROJECT_NAME}
)

# ============================================================
# Install robot resources
# ============================================================

install(
  DIRECTORY
    description
    launch
    config
    rviz
    worlds
    maps
  DESTINATION
    share/${PROJECT_NAME}
)

# ============================================================
# Install executable scripts, if present
# ============================================================

install(
  PROGRAMS
    scripts/system_manager_node.py
    scripts/location_manager_node.py
    scripts/front_scan_filter.py
    scripts/camera_publisher_node.py
    scripts/camera_obstacle_node.py
    scripts/camera_stream_node.py
    scripts/hospital_detector_node.py
    scripts/joystick_gate_node.py
    scripts/sensor_hub_node.py
    scripts/mpu9250.py
    scripts/pi_imu_node.py
    scripts/umbmark_node.py
    scripts/umbmark_analysis.py
  DESTINATION
    lib/${PROJECT_NAME}
)

# ============================================================
# Tests
# ============================================================

if(BUILD_TESTING)

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_urdf test/test_urdf.py)
  ament_add_pytest_test(test_launch test/test_launch.py)
  ament_add_pytest_test(test_camera_obstacle test/test_camera_obstacle.py)
  ament_add_pytest_test(test_camera_stream test/test_camera_stream.py)
  ament_add_pytest_test(test_sensor_hub test/test_sensor_hub.py)
  ament_add_pytest_test(test_pi_imu test/test_pi_imu.py)
  ament_add_pytest_test(test_umbmark test/test_umbmark.py)

endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
