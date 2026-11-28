cmake_minimum_required(VERSION 3.8)

project(robot_evaluation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR
   CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_executable(evaluation_node
    src/evaluation/main.cpp
    src/evaluation/evaluation_node.cpp
    src/evaluation/odometry_buffer.cpp
    src/evaluation/odometry_interpolator.cpp
    src/evaluation/odometry_synchronizer.cpp
    src/evaluation/odometry_aligner.cpp
    src/evaluation/odometry_error_calculator.cpp
    src/evaluation/running_statistics.cpp
    src/evaluation/pose_error_metrics.cpp
    src/evaluation/evaluation_metrics.cpp
)

target_include_directories(evaluation_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(evaluation_node
    rclcpp
    nav_msgs
    geometry_msgs
    tf2
)

install(TARGETS
    evaluation_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
    launch
    config
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    # OdometryBuffer tests
    ament_add_gtest(test_odometry_buffer
        test/test_odometry_buffer.cpp
        src/evaluation/odometry_buffer.cpp
    )

    target_include_directories(test_odometry_buffer PRIVATE
        include
    )

    ament_target_dependencies(test_odometry_buffer
        rclcpp
        nav_msgs
    )

    # OdometryInterpolator tests
    ament_add_gtest(test_odometry_interpolator
        test/test_odometry_interpolator.cpp
        src/evaluation/odometry_interpolator.cpp
    )

    target_include_directories(test_odometry_interpolator PRIVATE
        include
    )

    ament_target_dependencies(test_odometry_interpolator
        rclcpp
        nav_msgs
        geometry_msgs
        tf2
    )

    # OdometrySynchronizer tests
    ament_add_gtest(test_odometry_synchronizer
        test/test_odometry_synchronizer.cpp
        src/evaluation/odometry_buffer.cpp
        src/evaluation/odometry_interpolator.cpp
        src/evaluation/odometry_synchronizer.cpp
    )

    target_include_directories(
        test_odometry_synchronizer PRIVATE
        include
    )

    ament_target_dependencies(
        test_odometry_synchronizer
        rclcpp
        nav_msgs
        geometry_msgs
        tf2
    )

    ament_add_gtest(test_odometry_aligner
        test/test_odometry_aligner.cpp
        src/evaluation/odometry_aligner.cpp
    )

    target_include_directories(
        test_odometry_aligner
        PRIVATE include
    )

    ament_target_dependencies(
        test_odometry_aligner
        rclcpp
        nav_msgs
        geometry_msgs
        tf2
    )

    ament_add_gtest(
        test_odometry_error_calculator
        test/test_odometry_error_calculator.cpp
        src/evaluation/odometry_error_calculator.cpp
    )

    target_include_directories(
        test_odometry_error_calculator
        PRIVATE
        include
    )

    ament_target_dependencies(
        test_odometry_error_calculator
        rclcpp
    )

    ament_add_gtest(
        test_running_statistics
        test/test_running_statistics.cpp
        src/evaluation/running_statistics.cpp
    )

    target_include_directories(
        test_running_statistics
        PRIVATE
        include
    )

    ament_add_gtest(
        test_pose_error_metrics
        test/test_pose_error_metrics.cpp
        src/evaluation/pose_error_metrics.cpp
        src/evaluation/running_statistics.cpp
    )

    target_include_directories(
        test_pose_error_metrics
        PRIVATE
        include
    )

    ament_add_gtest(
        test_evaluation_metrics
        test/test_evaluation_metrics.cpp
        src/evaluation/evaluation_metrics.cpp
        src/evaluation/pose_error_metrics.cpp
        src/evaluation/running_statistics.cpp
    )

    target_include_directories(
        test_evaluation_metrics
        PRIVATE
        include
    )

    ament_target_dependencies(
        test_evaluation_metrics
        rclcpp
    )
endif()

ament_package()