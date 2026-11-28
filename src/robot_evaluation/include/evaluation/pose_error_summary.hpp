#ifndef ROBOT_EVALUATION__POSE_ERROR_SUMMARY_HPP_
#define ROBOT_EVALUATION__POSE_ERROR_SUMMARY_HPP_

#include <cstdint>

#include "evaluation/statistics_summary.hpp"

struct PoseErrorSummary
{
    std::uint64_t count{0};

    StatisticsSummary position{};

    StatisticsSummary longitudinal{};

    StatisticsSummary lateral{};

    StatisticsSummary yaw{};
};

#endif