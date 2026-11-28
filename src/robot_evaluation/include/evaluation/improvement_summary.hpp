#ifndef ROBOT_EVALUATION__IMPROVEMENT_SUMMARY_HPP_
#define ROBOT_EVALUATION__IMPROVEMENT_SUMMARY_HPP_

#include <optional>

struct ImprovementSummary
{
    std::optional<double> position{};

    std::optional<double> longitudinal{};

    std::optional<double> lateral{};

    std::optional<double> yaw{};
};

#endif