#ifndef ROBOT_EVALUATION__ALIGNED_SAMPLE_HPP_
#define ROBOT_EVALUATION__ALIGNED_SAMPLE_HPP_

#include <rclcpp/rclcpp.hpp>

#include "evaluation/pose_2d.hpp"

struct AlignedSample
{
    rclcpp::Time timestamp{0, 0, RCL_ROS_TIME};

    Pose2D ground_truth;

    Pose2D odometry;

    Pose2D localization;
};

#endif