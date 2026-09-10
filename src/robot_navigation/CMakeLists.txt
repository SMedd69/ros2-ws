cmake_minimum_required(VERSION 3.8)

project(robot_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(
  include
)

file(GLOB_RECURSE NAVIGATION_NODE_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
)

add_executable(navigation_node
  ${NAVIGATION_NODE_SOURCES}
)

ament_target_dependencies(navigation_node
  rclcpp
  geometry_msgs
)

install(
  TARGETS
    navigation_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()