cmake_minimum_required(VERSION 3.8)

project(robot_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============================================================
# Dependencies
# ============================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
)

# ============================================================
# Odometry Node
# ============================================================
file(GLOB_RECURSE ODOMETRY_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/odometry/*.cpp"
)

add_executable(odometry_node
  ${ODOMETRY_SOURCES}
)

ament_target_dependencies(odometry_node
  rclcpp
  robot_interfaces
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

# ============================================================
# Imu Node
# ============================================================
file(GLOB_RECURSE IMU_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/imu/*.cpp"
)

add_executable(imu_node
  ${IMU_SOURCES}
)

ament_target_dependencies(imu_node
  rclcpp
  sensor_msgs
)

# ============================================================
# Localization Node
# ============================================================
file(GLOB_RECURSE LOCALIZATION_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/localization/*.cpp"
)

add_executable(localization_node
  ${LOCALIZATION_SOURCES}
)

ament_target_dependencies(localization_node
  rclcpp
  nav_msgs
  sensor_msgs
  tf2
)

target_link_libraries(localization_node Eigen3::Eigen)

# ============================================================
# Installation
# ============================================================
install(
  TARGETS
    odometry_node
    imu_node
    localization_node
  DESTINATION lib/${PROJECT_NAME}
)

# ============================================================
# Tests
# ============================================================
if(BUILD_TESTING)

  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

endif()

ament_package()