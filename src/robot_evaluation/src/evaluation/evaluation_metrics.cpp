#include "evaluation/evaluation_metrics.hpp"

#include <cmath>
#include <stdexcept>

EvaluationMetrics::EvaluationMetrics(double minimum_linear_rmse, double minimum_angular_rmse)
    : minimum_linear_rmse_(minimum_linear_rmse), minimum_angular_rmse_(minimum_angular_rmse)
{
    if (!std::isfinite(minimum_linear_rmse_) || minimum_linear_rmse_ <= 0.0)
    {
        throw std::invalid_argument(
            "minimum_linear_rmse must be finite "
            "and strictly positive"
        );
    }

    if (!std::isfinite(minimum_angular_rmse_) || minimum_angular_rmse_ <= 0.0)
    {
        throw std::invalid_argument(
            "minimum_angular_rmse must be finite "
            "and strictly positive"
        );
    }
}

bool EvaluationMetrics::validateTimestamp(const rclcpp::Time& timestamp) const
{
    if (timestamp.get_clock_type() != RCL_ROS_TIME)
    {
        return false;
    }

    if (timestamp.nanoseconds() < 0)
    {
        return false;
    }

    if (!empty() && timestamp <= end_timestamp_)
    {
        return false;
    }

    return true;
}

std::optional<double> EvaluationMetrics::computeImprovement(double reference_rmse, double estimated_rmse, double minimum_reference_rmse)
{
    if (!std::isfinite(reference_rmse) || !std::isfinite(estimated_rmse) || !std::isfinite(minimum_reference_rmse))
    {
        return std::nullopt;
    }

    if (reference_rmse < 0.0 || estimated_rmse < 0.0 || minimum_reference_rmse <= 0.0)
    {
        return std::nullopt;
    }

    // Relative comparison is not meaningful
    // when the reference RMSE is too small.
    if (reference_rmse < minimum_reference_rmse)
    {
        return std::nullopt;
    }

    const double improvement = 100.0 * (1.0 - estimated_rmse / reference_rmse);

    if (!std::isfinite(improvement))
    {
        return std::nullopt;
    }

    return improvement;
}

bool EvaluationMetrics::add(const EvaluationSample& sample)
{
    const auto& timestamp = sample.aligned_sample.timestamp;

    if (!validateTimestamp(timestamp))
    {
        return false;
    }

    const bool first_sample = empty();

    // Create temporary copies.
    auto odometry = odometry_metrics_;
    auto localization = localization_metrics_;

    // Update both estimators.
    if (!odometry.add(sample.odometry_error) || !localization.add(sample.localization_error))
    {
        return false;
    }

    // Commit both updates.
    odometry_metrics_ = odometry;
    localization_metrics_ = localization;

    if (first_sample)
    {
        start_timestamp_ = timestamp;
    }

    end_timestamp_ = timestamp;

    return true;
}

EvaluationReport EvaluationMetrics::getReport() const
{
    EvaluationReport report;

    if (empty())
    {
        return report;
    }

    report.count = count();

    report.start_timestamp = start_timestamp_;

    report.end_timestamp = end_timestamp_;

    report.duration = (end_timestamp_ - start_timestamp_).seconds();

    // Retrieve estimator statistics.
    report.odometry = odometry_metrics_.getSummary();
    report.localization = localization_metrics_.getSummary();

    // Compute RMSE improvements.
    report.improvement.position = computeImprovement(report.odometry.position.rmse, report.localization.position.rmse, minimum_linear_rmse_);
    report.improvement.longitudinal = computeImprovement(report.odometry.longitudinal.rmse, report.localization.longitudinal.rmse, minimum_linear_rmse_);
    report.improvement.lateral = computeImprovement(report.odometry.lateral.rmse, report.localization.lateral.rmse, minimum_linear_rmse_);
    report.improvement.yaw = computeImprovement(report.odometry.yaw.rmse, report.localization.yaw.rmse, minimum_angular_rmse_);

    return report;
}

std::uint64_t EvaluationMetrics::count() const
{
    return odometry_metrics_.count();
}

bool EvaluationMetrics::empty() const
{
    return count() == 0;
}

void EvaluationMetrics::reset()
{
    odometry_metrics_.reset();

    localization_metrics_.reset();

    start_timestamp_ =
        rclcpp::Time(0, 0, RCL_ROS_TIME);

    end_timestamp_ =
        rclcpp::Time(0, 0, RCL_ROS_TIME);
}