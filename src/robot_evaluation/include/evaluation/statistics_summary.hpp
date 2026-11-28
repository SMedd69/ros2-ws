#ifndef ROBOT_EVALUATION__STATISTICS_SUMMARY_HPP_
#define ROBOT_EVALUATION__STATISTICS_SUMMARY_HPP_

#include <cstdint>

struct StatisticsSummary
{
    std::uint64_t count{0};

    double mean{0.0};

    double mae{0.0};
    double rmse{0.0};

    double variance{0.0};
    double standard_deviation{0.0};

    double minimum{0.0};
    double maximum{0.0};

    double max_absolute{0.0};

    double first{0.0};
    double last{0.0};
};

#endif