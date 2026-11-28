#include "evaluation/pose_error_metrics.hpp"

#include <cmath>

bool PoseErrorMetrics::validateError(
    const PoseError& error
)
{
    constexpr double PI =
        3.14159265358979323846;

    return
        std::isfinite(error.x) &&
        std::isfinite(error.y) &&

        std::isfinite(error.position) &&

        std::isfinite(error.longitudinal) &&
        std::isfinite(error.lateral) &&

        std::isfinite(error.yaw) &&
        std::isfinite(error.absolute_yaw) &&

        error.position >= 0.0 &&

        error.yaw >= -PI &&
        error.yaw <= PI &&

        error.absolute_yaw >= 0.0 &&
        error.absolute_yaw <= PI;
}

bool PoseErrorMetrics::add(
    const PoseError& error
)
{
    if (!validateError(error))
    {
        return false;
    }

    // Create temporary copies.
    auto position = position_statistics_;

    auto longitudinal = longitudinal_statistics_;

    auto lateral = lateral_statistics_;

    auto yaw = yaw_statistics_;

    // Update temporary statistics.
    if (!position.add(error.position) ||

        !longitudinal.add(error.longitudinal) ||

        !lateral.add(error.lateral) ||

        !yaw.add(error.yaw))
    {
        return false;
    }

    // Commit all updates.
    position_statistics_ = position;

    longitudinal_statistics_ = longitudinal;

    lateral_statistics_ = lateral;

    yaw_statistics_ = yaw;

    return true;
}

PoseErrorSummary PoseErrorMetrics::getSummary() const
{
    PoseErrorSummary summary;

    summary.count = count();

    summary.position =
        position_statistics_.getSummary();

    summary.longitudinal =
        longitudinal_statistics_.getSummary();

    summary.lateral =
        lateral_statistics_.getSummary();

    summary.yaw =
        yaw_statistics_.getSummary();

    return summary;
}

std::uint64_t PoseErrorMetrics::count() const
{
    return position_statistics_.count();
}

bool PoseErrorMetrics::empty() const
{
    return count() == 0;
}

void PoseErrorMetrics::reset()
{
    position_statistics_.reset();

    longitudinal_statistics_.reset();

    lateral_statistics_.reset();

    yaw_statistics_.reset();
}