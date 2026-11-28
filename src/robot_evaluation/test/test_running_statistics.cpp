#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "evaluation/running_statistics.hpp"

namespace
{
    constexpr double EPSILON = 1e-9;

    void expectEqualSummaries(
        const StatisticsSummary& actual,
        const StatisticsSummary& expected
    )
    {
        EXPECT_EQ(actual.count, expected.count);

        EXPECT_DOUBLE_EQ(actual.mean, expected.mean);
        EXPECT_DOUBLE_EQ(actual.mae, expected.mae);
        EXPECT_DOUBLE_EQ(actual.rmse, expected.rmse);

        EXPECT_DOUBLE_EQ(
            actual.variance,
            expected.variance
        );

        EXPECT_DOUBLE_EQ(
            actual.standard_deviation,
            expected.standard_deviation
        );

        EXPECT_DOUBLE_EQ(
            actual.minimum,
            expected.minimum
        );

        EXPECT_DOUBLE_EQ(
            actual.maximum,
            expected.maximum
        );

        EXPECT_DOUBLE_EQ(
            actual.max_absolute,
            expected.max_absolute
        );

        EXPECT_DOUBLE_EQ(actual.first, expected.first);
        EXPECT_DOUBLE_EQ(actual.last, expected.last);
    }
}

class RunningStatisticsTest
    : public ::testing::Test
{
protected:

    RunningStatistics statistics_;
};

TEST_F(RunningStatisticsTest, InitialState)
{
    EXPECT_TRUE(statistics_.empty());

    EXPECT_EQ(statistics_.count(), 0u);

    expectEqualSummaries(
        statistics_.getSummary(),
        StatisticsSummary{}
    );
}

TEST_F(RunningStatisticsTest, SingleValue)
{
    ASSERT_TRUE(statistics_.add(-5.0));

    const auto summary = statistics_.getSummary();

    EXPECT_FALSE(statistics_.empty());

    EXPECT_EQ(summary.count, 1u);

    EXPECT_DOUBLE_EQ(summary.mean, -5.0);
    EXPECT_DOUBLE_EQ(summary.mae, 5.0);
    EXPECT_DOUBLE_EQ(summary.rmse, 5.0);

    EXPECT_DOUBLE_EQ(summary.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.standard_deviation, 0.0);

    EXPECT_DOUBLE_EQ(summary.minimum, -5.0);
    EXPECT_DOUBLE_EQ(summary.maximum, -5.0);
    EXPECT_DOUBLE_EQ(summary.max_absolute, 5.0);

    EXPECT_DOUBLE_EQ(summary.first, -5.0);
    EXPECT_DOUBLE_EQ(summary.last, -5.0);
}

TEST_F(RunningStatisticsTest, ConstantValues)
{
    for (int i = 0; i < 1000; ++i)
    {
        ASSERT_TRUE(statistics_.add(3.5));
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 1000u);

    EXPECT_DOUBLE_EQ(summary.mean, 3.5);
    EXPECT_DOUBLE_EQ(summary.mae, 3.5);
    EXPECT_DOUBLE_EQ(summary.rmse, 3.5);

    EXPECT_DOUBLE_EQ(summary.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.standard_deviation, 0.0);

    EXPECT_DOUBLE_EQ(summary.minimum, 3.5);
    EXPECT_DOUBLE_EQ(summary.maximum, 3.5);
}

TEST_F(RunningStatisticsTest, PositiveValues)
{
    for (int i = 1; i <= 5; ++i)
    {
        ASSERT_TRUE(
            statistics_.add(static_cast<double>(i))
        );
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 5u);

    EXPECT_NEAR(summary.mean, 3.0, EPSILON);
    EXPECT_NEAR(summary.mae, 3.0, EPSILON);

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(11.0),
        EPSILON
    );

    EXPECT_NEAR(summary.variance, 2.0, EPSILON);

    EXPECT_NEAR(
        summary.standard_deviation,
        std::sqrt(2.0),
        EPSILON
    );
}

TEST_F(RunningStatisticsTest, NegativeValues)
{
    for (int i = 1; i <= 5; ++i)
    {
        ASSERT_TRUE(
            statistics_.add(-static_cast<double>(i))
        );
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 5u);

    EXPECT_NEAR(summary.mean, -3.0, EPSILON);
    EXPECT_NEAR(summary.mae, 3.0, EPSILON);

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(11.0),
        EPSILON
    );

    EXPECT_NEAR(summary.variance, 2.0, EPSILON);

    EXPECT_DOUBLE_EQ(summary.minimum, -5.0);
    EXPECT_DOUBLE_EQ(summary.maximum, -1.0);
    EXPECT_DOUBLE_EQ(summary.max_absolute, 5.0);
}

TEST_F(RunningStatisticsTest, MixedValues)
{
    const double values[] = {
        -0.02,
         0.01,
         0.03,
        -0.01,
         0.04
    };

    for (const double value : values)
    {
        ASSERT_TRUE(statistics_.add(value));
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 5u);

    EXPECT_NEAR(summary.mean, 0.01, EPSILON);
    EXPECT_NEAR(summary.mae, 0.022, EPSILON);

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(0.00062),
        EPSILON
    );

    EXPECT_NEAR(
        summary.variance,
        0.00052,
        EPSILON
    );

    EXPECT_NEAR(
        summary.standard_deviation,
        std::sqrt(0.00052),
        EPSILON
    );

    EXPECT_DOUBLE_EQ(summary.minimum, -0.02);
    EXPECT_DOUBLE_EQ(summary.maximum, 0.04);
    EXPECT_DOUBLE_EQ(summary.max_absolute, 0.04);

    EXPECT_DOUBLE_EQ(summary.first, -0.02);
    EXPECT_DOUBLE_EQ(summary.last, 0.04);
}

TEST_F(RunningStatisticsTest, ZeroValues)
{
    for (int i = 0; i < 100; ++i)
    {
        ASSERT_TRUE(statistics_.add(0.0));
    }

    StatisticsSummary expected;

    expected.count = 100;

    expectEqualSummaries(
        statistics_.getSummary(),
        expected
    );
}

TEST_F(RunningStatisticsTest, MeanCancellation)
{
    ASSERT_TRUE(statistics_.add(-10.0));
    ASSERT_TRUE(statistics_.add(10.0));

    const auto summary = statistics_.getSummary();

    EXPECT_NEAR(summary.mean, 0.0, EPSILON);

    EXPECT_NEAR(summary.mae, 10.0, EPSILON);
    EXPECT_NEAR(summary.rmse, 10.0, EPSILON);

    EXPECT_NEAR(summary.variance, 100.0, EPSILON);

    EXPECT_NEAR(
        summary.standard_deviation,
        10.0,
        EPSILON
    );
}

TEST_F(RunningStatisticsTest, MinimumMaximum)
{
    ASSERT_TRUE(statistics_.add(4.0));
    ASSERT_TRUE(statistics_.add(-2.0));
    ASSERT_TRUE(statistics_.add(7.0));
    ASSERT_TRUE(statistics_.add(-8.0));
    ASSERT_TRUE(statistics_.add(3.0));

    const auto summary = statistics_.getSummary();

    EXPECT_DOUBLE_EQ(summary.minimum, -8.0);
    EXPECT_DOUBLE_EQ(summary.maximum, 7.0);
}

TEST_F(RunningStatisticsTest, MaxAbsolute)
{
    ASSERT_TRUE(statistics_.add(-15.0));
    ASSERT_TRUE(statistics_.add(8.0));
    ASSERT_TRUE(statistics_.add(12.0));

    EXPECT_DOUBLE_EQ(
        statistics_.getSummary().max_absolute,
        15.0
    );

    ASSERT_TRUE(statistics_.add(20.0));

    EXPECT_DOUBLE_EQ(
        statistics_.getSummary().max_absolute,
        20.0
    );
}

TEST_F(RunningStatisticsTest, FirstAndLast)
{
    ASSERT_TRUE(statistics_.add(3.0));
    ASSERT_TRUE(statistics_.add(10.0));
    ASSERT_TRUE(statistics_.add(-5.0));
    ASSERT_TRUE(statistics_.add(2.0));

    const auto summary = statistics_.getSummary();

    EXPECT_DOUBLE_EQ(summary.first, 3.0);
    EXPECT_DOUBLE_EQ(summary.last, 2.0);
}

TEST_F(RunningStatisticsTest, IncrementalUpdates)
{
    ASSERT_TRUE(statistics_.add(2.0));

    auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 1u);
    EXPECT_NEAR(summary.mean, 2.0, EPSILON);
    EXPECT_NEAR(summary.variance, 0.0, EPSILON);

    ASSERT_TRUE(statistics_.add(4.0));

    summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 2u);
    EXPECT_NEAR(summary.mean, 3.0, EPSILON);
    EXPECT_NEAR(summary.variance, 1.0, EPSILON);

    ASSERT_TRUE(statistics_.add(6.0));

    summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 3u);
    EXPECT_NEAR(summary.mean, 4.0, EPSILON);

    EXPECT_NEAR(
        summary.variance,
        8.0 / 3.0,
        EPSILON
    );

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(56.0 / 3.0),
        EPSILON
    );
}TEST_F(RunningStatisticsTest, PopulationVariance)
{
    const double values[] = {
        2.0, 4.0, 4.0, 4.0,
        5.0, 5.0, 7.0, 9.0
    };

    for (const double value : values)
    {
        ASSERT_TRUE(statistics_.add(value));
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, 8u);

    EXPECT_NEAR(summary.mean, 5.0, EPSILON);
    EXPECT_NEAR(summary.variance, 4.0, EPSILON);

    EXPECT_NEAR(
        summary.standard_deviation,
        2.0,
        EPSILON
    );
}

TEST_F(RunningStatisticsTest, NumericalStability)
{
    constexpr double BASE = 1e9;

    ASSERT_TRUE(statistics_.add(BASE + 1.0));
    ASSERT_TRUE(statistics_.add(BASE + 2.0));
    ASSERT_TRUE(statistics_.add(BASE + 3.0));

    const auto summary = statistics_.getSummary();

    EXPECT_NEAR(
        summary.mean,
        BASE + 2.0,
        EPSILON
    );

    EXPECT_NEAR(
        summary.variance,
        2.0 / 3.0,
        EPSILON
    );

    EXPECT_NEAR(
        summary.standard_deviation,
        std::sqrt(2.0 / 3.0),
        EPSILON
    );
}

TEST_F(RunningStatisticsTest, LargeDataset)
{
    constexpr std::uint64_t SAMPLE_COUNT =
        1000000;

    for (std::uint64_t i = 0; i < SAMPLE_COUNT; ++i)
    {
        const double value =
            (i % 2 == 0) ? -2.0 : 2.0;

        ASSERT_TRUE(statistics_.add(value));
    }

    const auto summary = statistics_.getSummary();

    EXPECT_EQ(summary.count, SAMPLE_COUNT);

    EXPECT_NEAR(summary.mean, 0.0, EPSILON);
    EXPECT_NEAR(summary.mae, 2.0, EPSILON);
    EXPECT_NEAR(summary.rmse, 2.0, EPSILON);

    EXPECT_NEAR(summary.variance, 4.0, EPSILON);

    EXPECT_NEAR(
        summary.standard_deviation,
        2.0,
        EPSILON
    );

    EXPECT_DOUBLE_EQ(summary.minimum, -2.0);
    EXPECT_DOUBLE_EQ(summary.maximum, 2.0);

    EXPECT_DOUBLE_EQ(summary.first, -2.0);
    EXPECT_DOUBLE_EQ(summary.last, 2.0);
}

TEST_F(RunningStatisticsTest, RejectNaN)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(statistics_.add(nan));

    EXPECT_TRUE(statistics_.empty());

    EXPECT_EQ(statistics_.count(), 0u);
}

TEST_F(RunningStatisticsTest, RejectInfinity)
{
    const double infinity =
        std::numeric_limits<double>::infinity();

    EXPECT_FALSE(statistics_.add(infinity));

    EXPECT_FALSE(statistics_.add(-infinity));

    EXPECT_TRUE(statistics_.empty());

    EXPECT_EQ(statistics_.count(), 0u);
}

TEST_F(RunningStatisticsTest, RejectOverflow)
{
    const double max_value =
        std::numeric_limits<double>::max();

    // Overflow when computing value * value.
    EXPECT_FALSE(statistics_.add(max_value));

    EXPECT_TRUE(statistics_.empty());

    // Each squared value is representable,
    // but the Welford accumulator would overflow.
    ASSERT_TRUE(statistics_.add(1e154));

    const auto previous =
        statistics_.getSummary();

    EXPECT_FALSE(statistics_.add(-1e154));

    expectEqualSummaries(
        statistics_.getSummary(),
        previous
    );
}

TEST_F(RunningStatisticsTest, PreserveStateOnFailure)
{
    ASSERT_TRUE(statistics_.add(-3.0));
    ASSERT_TRUE(statistics_.add(5.0));
    ASSERT_TRUE(statistics_.add(8.0));

    const auto previous =
        statistics_.getSummary();

    const double invalid_values[] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::max()
    };

    for (const double value : invalid_values)
    {
        EXPECT_FALSE(statistics_.add(value));

        expectEqualSummaries(
            statistics_.getSummary(),
            previous
        );
    }

    // Verify that valid updates still work.
    ASSERT_TRUE(statistics_.add(2.0));

    const auto summary =
        statistics_.getSummary();

    EXPECT_EQ(summary.count, 4u);
    EXPECT_NEAR(summary.mean, 3.0, EPSILON);
    EXPECT_DOUBLE_EQ(summary.last, 2.0);
}

TEST_F(RunningStatisticsTest, Reset)
{
    ASSERT_TRUE(statistics_.add(-5.0));
    ASSERT_TRUE(statistics_.add(10.0));
    ASSERT_TRUE(statistics_.add(20.0));

    statistics_.reset();

    EXPECT_TRUE(statistics_.empty());

    EXPECT_EQ(statistics_.count(), 0u);

    expectEqualSummaries(
        statistics_.getSummary(),
        StatisticsSummary{}
    );

    // Start a completely new statistical session.
    ASSERT_TRUE(statistics_.add(-7.0));

    const auto summary =
        statistics_.getSummary();

    EXPECT_EQ(summary.count, 1u);

    EXPECT_DOUBLE_EQ(summary.mean, -7.0);
    EXPECT_DOUBLE_EQ(summary.mae, 7.0);
    EXPECT_DOUBLE_EQ(summary.rmse, 7.0);

    EXPECT_DOUBLE_EQ(summary.minimum, -7.0);
    EXPECT_DOUBLE_EQ(summary.maximum, -7.0);

    EXPECT_DOUBLE_EQ(summary.max_absolute, 7.0);

    EXPECT_DOUBLE_EQ(summary.variance, 0.0);

    EXPECT_DOUBLE_EQ(summary.first, -7.0);
    EXPECT_DOUBLE_EQ(summary.last, -7.0);
}