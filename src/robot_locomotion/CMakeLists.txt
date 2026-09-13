cmake_minimum_required(VERSION 3.8)

project(robot_locomotion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)

include_directories(
  include
)

# ============================================================
# Differential Drive Node
# ============================================================

file(GLOB_RECURSE DIFFERENTIAL_DRIVE_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/differential_drive/*.cpp"
)

add_executable(differential_drive_node
  ${DIFFERENTIAL_DRIVE_SOURCES}
)

ament_target_dependencies(differential_drive_node
  rclcpp
  sensor_msgs
  robot_interfaces
)

# ============================================================
# Installation
# ============================================================

install(
  TARGETS
    differential_drive_node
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
