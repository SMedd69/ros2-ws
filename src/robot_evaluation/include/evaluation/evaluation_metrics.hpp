#ifndef ROBOT_EVALUATION__EVALUATION_METRICS_HPP_
#define ROBOT_EVALUATION__EVALUATION_METRICS_HPP_

#include <cstdint>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include "evaluation/evaluation_sample.hpp"
#include "evaluation/evaluation_report.hpp"
#include "evaluation/pose_error_metrics.hpp"

class EvaluationMetrics
{
public:
    explicit EvaluationMetrics(double minimum_linear_rmse = 1e-4, double minimum_angular_rmse = 1e-4);

    bool add(const EvaluationSample& sample);

    EvaluationReport getReport() const;

    std::uint64_t count() const;

    bool empty() const;

    void reset();

private:

    bool validateTimestamp(const rclcpp::Time& timestamp) const;

    static std::optional<double> computeImprovement(
        double reference_rmse,
        double estimated_rmse,
        double minimum_reference_rmse
    );

    PoseErrorMetrics odometry_metrics_;
    PoseErrorMetrics localization_metrics_;

    rclcpp::Time start_timestamp_{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time end_timestamp_{ 0, 0, RCL_ROS_TIME };

    double minimum_linear_rmse_;
    double minimum_angular_rmse_;
};

#endif