#ifndef ROBOT_EVALUATION__RUNNING_STATISTICS_HPP_
#define ROBOT_EVALUATION__RUNNING_STATISTICS_HPP_

#include <cstdint>

#include "evaluation/statistics_summary.hpp"

class RunningStatistics
{
public:
    RunningStatistics() = default;

    bool add(double value);

    StatisticsSummary getSummary() const;

    std::uint64_t count() const;

    bool empty() const;

    void reset();

private:
    std::uint64_t count_{0};

    double mean_{0.0};
    double m2_{0.0};

    double mean_absolute_{0.0};
    double mean_squared_{0.0};

    double minimum_{0.0};
    double maximum_{0.0};

    double max_absolute_{0.0};

    double first_{0.0};
    double last_{0.0};
};

#endif