#ifndef ROBOT_EVALUATION__EVALUATION_REPORT_HPP_
#define ROBOT_EVALUATION__EVALUATION_REPORT_HPP_

#include <cstdint>

#include <rclcpp/rclcpp.hpp>

#include "evaluation/pose_error_summary.hpp"
#include "evaluation/improvement_summary.hpp"

struct EvaluationReport
{
    std::uint64_t count{0};

    rclcpp::Time start_timestamp{
        0, 0, RCL_ROS_TIME
    };

    rclcpp::Time end_timestamp{
        0, 0, RCL_ROS_TIME
    };

    double duration{0.0};

    PoseErrorSummary odometry{};

    PoseErrorSummary localization{};

    ImprovementSummary improvement{};
};

#endif