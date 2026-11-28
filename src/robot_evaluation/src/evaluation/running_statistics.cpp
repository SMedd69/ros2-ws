#include "evaluation/running_statistics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

bool RunningStatistics::add(double value)
{
    if (!std::isfinite(value))
    {
        return false;
    }

    if (count_ == std::numeric_limits<std::uint64_t>::max())
    {
        return false;
    }

    const double absolute_value = std::abs(value);
    const double squared_value = value * value;

    if (!std::isfinite(squared_value))
    {
        return false;
    }

    const std::uint64_t new_count = count_ + 1;

    const double n = static_cast<double>(new_count);

    // Welford's online algorithm.
    const double delta = value - mean_;

    const double new_mean = mean_ + delta / n;

    const double delta2 = value - new_mean;

    const double new_m2 = m2_ + delta * delta2;

    // Incremental mean absolute error.
    const double new_mean_absolute =
        mean_absolute_ +
        (absolute_value - mean_absolute_) / n;

    // Incremental mean squared error.
    const double new_mean_squared =
        mean_squared_ +
        (squared_value - mean_squared_) / n;

    // Validate the new state before committing it.
    if (!std::isfinite(new_mean) ||
        !std::isfinite(new_m2) ||
        !std::isfinite(new_mean_absolute) ||
        !std::isfinite(new_mean_squared))
    {
        return false;
    }

    if (count_ == 0)
    {
        first_ = value;

        minimum_ = value;
        maximum_ = value;

        max_absolute_ = absolute_value;
    }
    else
    {
        minimum_ = std::min(minimum_, value);
        maximum_ = std::max(maximum_, value);

        max_absolute_ = std::max(
            max_absolute_,
            absolute_value
        );
    }

    count_ = new_count;

    mean_ = new_mean;
    m2_ = new_m2;

    mean_absolute_ = new_mean_absolute;
    mean_squared_ = new_mean_squared;

    last_ = value;

    return true;
}

StatisticsSummary RunningStatistics::getSummary() const
{
    StatisticsSummary summary;

    if (empty())
    {
        return summary;
    }

    const double n = static_cast<double>(count_);

    summary.count = count_;

    summary.mean = mean_;

    summary.mae = mean_absolute_;

    summary.rmse = std::sqrt(
        std::max(0.0, mean_squared_)
    );

    summary.variance = std::max(
        0.0,
        m2_ / n
    );

    summary.standard_deviation =
        std::sqrt(summary.variance);

    summary.minimum = minimum_;
    summary.maximum = maximum_;

    summary.max_absolute = max_absolute_;

    summary.first = first_;
    summary.last = last_;

    return summary;
}

std::uint64_t RunningStatistics::count() const
{
    return count_;
}

bool RunningStatistics::empty() const
{
    return count_ == 0;
}

void RunningStatistics::reset()
{
    count_ = 0;

    mean_ = 0.0;
    m2_ = 0.0;

    mean_absolute_ = 0.0;
    mean_squared_ = 0.0;

    minimum_ = 0.0;
    maximum_ = 0.0;

    max_absolute_ = 0.0;

    first_ = 0.0;
    last_ = 0.0;
}