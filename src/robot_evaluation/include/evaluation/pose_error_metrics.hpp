#ifndef ROBOT_EVALUATION__POSE_ERROR_METRICS_HPP_
#define ROBOT_EVALUATION__POSE_ERROR_METRICS_HPP_

#include <cstdint>

#include "evaluation/pose_error.hpp"
#include "evaluation/pose_error_summary.hpp"
#include "evaluation/running_statistics.hpp"

class PoseErrorMetrics
{
public:
    PoseErrorMetrics() = default;

    bool add(const PoseError& error);

    PoseErrorSummary getSummary() const;

    std::uint64_t count() const;

    bool empty() const;

    void reset();

private:

    static bool validateError(
        const PoseError& error
    );

    RunningStatistics position_statistics_;

    RunningStatistics longitudinal_statistics_;

    RunningStatistics lateral_statistics_;

    RunningStatistics yaw_statistics_;
};

#endif