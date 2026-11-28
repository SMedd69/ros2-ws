#ifndef ROBOT_EVALUATION__SYNCHRONIZED_SAMPLE_HPP_
#define ROBOT_EVALUATION__SYNCHRONIZED_SAMPLE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

struct SynchronizedSample
{
    rclcpp::Time timestamp{0, 0, RCL_ROS_TIME};

    nav_msgs::msg::Odometry ground_truth;

    nav_msgs::msg::Odometry odometry;

    nav_msgs::msg::Odometry localization;
};

#endif