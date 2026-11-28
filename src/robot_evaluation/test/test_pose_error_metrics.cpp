#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <initializer_list>

#include "evaluation/pose_error.hpp"
#include "evaluation/pose_error_summary.hpp"
#include "evaluation/pose_error_metrics.hpp"

namespace
{
    constexpr double PI =
        3.14159265358979323846;

    constexpr double EPSILON = 1e-9;

    double degreesToRadians(double degrees)
    {
        return degrees * PI / 180.0;
    }

    PoseError makeError(
        double longitudinal = 0.0,
        double lateral = 0.0,
        double yaw = 0.0
    )
    {
        PoseError error;

        error.x = longitudinal;
        error.y = lateral;

        error.position = std::hypot(
            longitudinal,
            lateral
        );

        error.longitudinal = longitudinal;
        error.lateral = lateral;

        error.yaw = yaw;
        error.absolute_yaw = std::abs(yaw);

        return error;
    }

    void expectEqualStatistics(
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

        EXPECT_DOUBLE_EQ(actual.minimum, expected.minimum);
        EXPECT_DOUBLE_EQ(actual.maximum, expected.maximum);

        EXPECT_DOUBLE_EQ(
            actual.max_absolute,
            expected.max_absolute
        );

        EXPECT_DOUBLE_EQ(actual.first, expected.first);
        EXPECT_DOUBLE_EQ(actual.last, expected.last);
    }

    void expectEqualSummaries(
        const PoseErrorSummary& actual,
        const PoseErrorSummary& expected
    )
    {
        EXPECT_EQ(actual.count, expected.count);

        expectEqualStatistics(
            actual.position,
            expected.position
        );

        expectEqualStatistics(
            actual.longitudinal,
            expected.longitudinal
        );

        expectEqualStatistics(
            actual.lateral,
            expected.lateral
        );

        expectEqualStatistics(
            actual.yaw,
            expected.yaw
        );
    }

    void expectConsistentCounts(
        const PoseErrorSummary& summary,
        std::uint64_t expected_count
    )
    {
        EXPECT_EQ(summary.count, expected_count);

        EXPECT_EQ(summary.position.count, expected_count);
        EXPECT_EQ(summary.longitudinal.count, expected_count);
        EXPECT_EQ(summary.lateral.count, expected_count);
        EXPECT_EQ(summary.yaw.count, expected_count);
    }
}

class PoseErrorMetricsTest
    : public ::testing::Test
{
protected:

    PoseErrorMetrics metrics_;
};

TEST_F(PoseErrorMetricsTest, InitialState)
{
    EXPECT_TRUE(metrics_.empty());

    EXPECT_EQ(metrics_.count(), 0u);

    expectEqualSummaries(
        metrics_.getSummary(),
        PoseErrorSummary{}
    );
}

TEST_F(PoseErrorMetricsTest, SingleSample)
{
    const double yaw = degreesToRadians(-10.0);

    const auto error = makeError(
        0.03,
        0.04,
        yaw
    );

    ASSERT_TRUE(metrics_.add(error));

    const auto summary = metrics_.getSummary();

    EXPECT_FALSE(metrics_.empty());

    expectConsistentCounts(summary, 1u);

    EXPECT_NEAR(summary.position.mean, 0.05, EPSILON);

    EXPECT_NEAR(
        summary.longitudinal.mean,
        0.03,
        EPSILON
    );

    EXPECT_NEAR(summary.lateral.mean, 0.04, EPSILON);

    EXPECT_NEAR(summary.yaw.mean, yaw, EPSILON);

    EXPECT_NEAR(summary.yaw.mae, std::abs(yaw), EPSILON);

    EXPECT_NEAR(summary.position.rmse, 0.05, EPSILON);

    EXPECT_DOUBLE_EQ(summary.position.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.yaw.variance, 0.0);
}

TEST_F(PoseErrorMetricsTest, ZeroErrors)
{
    for (int i = 0; i < 100; ++i)
    {
        ASSERT_TRUE(metrics_.add(makeError()));
    }

    PoseErrorSummary expected;

    expected.count = 100;

    expected.position.count = 100;
    expected.longitudinal.count = 100;
    expected.lateral.count = 100;
    expected.yaw.count = 100;

    expectEqualSummaries(
        metrics_.getSummary(),
        expected
    );
}

TEST_F(PoseErrorMetricsTest, MultipleSamples)
{
    ASSERT_TRUE(metrics_.add(
        makeError(0.01, 0.0, 0.1)
    ));

    ASSERT_TRUE(metrics_.add(
        makeError(0.02, 0.0, 0.2)
    ));

    ASSERT_TRUE(metrics_.add(
        makeError(0.03, 0.0, 0.3)
    ));

    const auto summary = metrics_.getSummary();

    EXPECT_EQ(metrics_.count(), 3u);

    expectConsistentCounts(summary, 3u);

    EXPECT_NEAR(summary.position.mean, 0.02, EPSILON);

    EXPECT_NEAR(
        summary.longitudinal.mean,
        0.02,
        EPSILON
    );

    EXPECT_DOUBLE_EQ(summary.lateral.mean, 0.0);

    EXPECT_NEAR(summary.yaw.mean, 0.2, EPSILON);
}

TEST_F(PoseErrorMetricsTest, PositionStatistics)
{
    ASSERT_TRUE(metrics_.add(makeError(0.01)));
    ASSERT_TRUE(metrics_.add(makeError(0.02)));
    ASSERT_TRUE(metrics_.add(makeError(0.03)));

    const auto summary =
        metrics_.getSummary().position;

    EXPECT_EQ(summary.count, 3u);

    EXPECT_NEAR(summary.mean, 0.02, EPSILON);
    EXPECT_NEAR(summary.mae, 0.02, EPSILON);

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(0.0014 / 3.0),
        EPSILON
    );

    EXPECT_NEAR(
        summary.variance,
        0.0002 / 3.0,
        EPSILON
    );

    EXPECT_NEAR(summary.minimum, 0.01, EPSILON);
    EXPECT_NEAR(summary.maximum, 0.03, EPSILON);

    EXPECT_NEAR(summary.max_absolute, 0.03, EPSILON);
}

TEST_F(PoseErrorMetricsTest, LongitudinalStatistics)
{
    ASSERT_TRUE(metrics_.add(makeError(-0.02)));
    ASSERT_TRUE(metrics_.add(makeError(0.01)));
    ASSERT_TRUE(metrics_.add(makeError(-0.03)));

    const auto summary =
        metrics_.getSummary().longitudinal;

    EXPECT_NEAR(
        summary.mean,
        -0.04 / 3.0,
        EPSILON
    );

    EXPECT_NEAR(summary.mae, 0.02, EPSILON);

    EXPECT_NEAR(
        summary.rmse,
        std::sqrt(0.0014 / 3.0),
        EPSILON
    );

    EXPECT_NEAR(summary.minimum, -0.03, EPSILON);
    EXPECT_NEAR(summary.maximum, 0.01, EPSILON);

    EXPECT_NEAR(summary.max_absolute, 0.03, EPSILON);
}

TEST_F(PoseErrorMetricsTest, LateralStatistics)
{
    ASSERT_TRUE(metrics_.add(makeError(0.0, -0.04)));
    ASSERT_TRUE(metrics_.add(makeError(0.0, 0.04)));

    const auto summary =
        metrics_.getSummary().lateral;

    EXPECT_NEAR(summary.mean, 0.0, EPSILON);

    EXPECT_NEAR(summary.mae, 0.04, EPSILON);
    EXPECT_NEAR(summary.rmse, 0.04, EPSILON);

    EXPECT_NEAR(summary.variance, 0.0016, EPSILON);

    EXPECT_NEAR(
        summary.standard_deviation,
        0.04,
        EPSILON
    );

    EXPECT_NEAR(summary.minimum, -0.04, EPSILON);
    EXPECT_NEAR(summary.maximum, 0.04, EPSILON);
}

TEST_F(PoseErrorMetricsTest, YawStatistics)
{
    const double values[] = {
        -10.0,
         10.0,
         -5.0,
          5.0
    };

    for (const double value : values)
    {
        ASSERT_TRUE(metrics_.add(
            makeError(
                0.0,
                0.0,
                degreesToRadians(value)
            )
        ));
    }

    const auto summary =
        metrics_.getSummary().yaw;

    EXPECT_NEAR(summary.mean, 0.0, EPSILON);

    EXPECT_NEAR(
        summary.mae,
        degreesToRadians(7.5),
        EPSILON
    );

    EXPECT_NEAR(
        summary.rmse,
        degreesToRadians(std::sqrt(62.5)),
        EPSILON
    );

    EXPECT_NEAR(
        summary.minimum,
        degreesToRadians(-10.0),
        EPSILON
    );

    EXPECT_NEAR(
        summary.maximum,
        degreesToRadians(10.0),
        EPSILON
    );

    EXPECT_NEAR(
        summary.max_absolute,
        degreesToRadians(10.0),
        EPSILON
    );
}

TEST_F(PoseErrorMetricsTest, IndependentStatistics)
{
    ASSERT_TRUE(metrics_.add(
        makeError(3.0, 4.0, 0.1)
    ));

    ASSERT_TRUE(metrics_.add(
        makeError(-3.0, 4.0, -0.1)
    ));

    const auto summary = metrics_.getSummary();

    EXPECT_NEAR(summary.position.mean, 5.0, EPSILON);
    EXPECT_NEAR(summary.position.rmse, 5.0, EPSILON);

    EXPECT_NEAR(summary.longitudinal.mean, 0.0, EPSILON);
    EXPECT_NEAR(summary.longitudinal.rmse, 3.0, EPSILON);

    EXPECT_NEAR(summary.lateral.mean, 4.0, EPSILON);
    EXPECT_NEAR(summary.lateral.rmse, 4.0, EPSILON);

    EXPECT_NEAR(summary.yaw.mean, 0.0, EPSILON);
    EXPECT_NEAR(summary.yaw.rmse, 0.1, EPSILON);
}

TEST_F(PoseErrorMetricsTest, ConsistentCounts)
{
    constexpr std::uint64_t SAMPLE_COUNT = 1000;

    for (std::uint64_t i = 1; i <= SAMPLE_COUNT; ++i)
    {
        const double value =
            static_cast<double>(i) * 0.001;

        ASSERT_TRUE(metrics_.add(
            makeError(value, -value, 0.1)
        ));

        EXPECT_EQ(metrics_.count(), i);

        expectConsistentCounts(
            metrics_.getSummary(),
            i
        );
    }
}

TEST_F(PoseErrorMetricsTest, FirstAndLast)
{
    const auto first = makeError(
        0.03,
        0.04,
        0.1
    );

    const auto last = makeError(
        -0.06,
         0.08,
        -0.2
    );

    ASSERT_TRUE(metrics_.add(first));

    ASSERT_TRUE(metrics_.add(
        makeError(0.01, 0.02, 0.0)
    ));

    ASSERT_TRUE(metrics_.add(last));

    const auto summary = metrics_.getSummary();

    EXPECT_DOUBLE_EQ(summary.position.first, first.position);
    EXPECT_DOUBLE_EQ(summary.position.last, last.position);

    EXPECT_DOUBLE_EQ(
        summary.longitudinal.first,
        first.longitudinal
    );

    EXPECT_DOUBLE_EQ(
        summary.longitudinal.last,
        last.longitudinal
    );

    EXPECT_DOUBLE_EQ(summary.lateral.first, first.lateral);
    EXPECT_DOUBLE_EQ(summary.lateral.last, last.lateral);

    EXPECT_DOUBLE_EQ(summary.yaw.first, first.yaw);
    EXPECT_DOUBLE_EQ(summary.yaw.last, last.yaw);
}

TEST_F(PoseErrorMetricsTest, AngularBoundaries)
{
    ASSERT_TRUE(metrics_.add(
        makeError(0.0, 0.0, -PI)
    ));

    ASSERT_TRUE(metrics_.add(
        makeError(0.0, 0.0, PI)
    ));

    const auto summary =
        metrics_.getSummary().yaw;

    EXPECT_EQ(summary.count, 2u);

    EXPECT_NEAR(summary.mean, 0.0, EPSILON);

    EXPECT_NEAR(summary.mae, PI, EPSILON);
    EXPECT_NEAR(summary.rmse, PI, EPSILON);

    EXPECT_NEAR(summary.minimum, -PI, EPSILON);
    EXPECT_NEAR(summary.maximum, PI, EPSILON);
}

TEST_F(PoseErrorMetricsTest, RejectNaN)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    double PoseError::* fields[] = {
        &PoseError::x,
        &PoseError::y,
        &PoseError::position,
        &PoseError::longitudinal,
        &PoseError::lateral,
        &PoseError::yaw,
        &PoseError::absolute_yaw
    };

    for (const auto field : fields)
    {
        auto error = makeError(0.03, 0.04, 0.1);

        error.*field = nan;

        EXPECT_FALSE(metrics_.add(error));

        EXPECT_TRUE(metrics_.empty());

        expectConsistentCounts(
            metrics_.getSummary(),
            0u
        );
    }
}

TEST_F(PoseErrorMetricsTest, RejectInfinity)
{
    const double infinity =
        std::numeric_limits<double>::infinity();

    double PoseError::* fields[] = {
        &PoseError::x,
        &PoseError::y,
        &PoseError::position,
        &PoseError::longitudinal,
        &PoseError::lateral,
        &PoseError::yaw,
        &PoseError::absolute_yaw
    };

    for (const auto field : fields)
    {
        for (const double value : {infinity, -infinity})
        {
            auto error = makeError(0.03, 0.04, 0.1);

            error.*field = value;

            EXPECT_FALSE(metrics_.add(error));

            EXPECT_TRUE(metrics_.empty());

            expectConsistentCounts(
                metrics_.getSummary(),
                0u
            );
        }
    }
}

TEST_F(PoseErrorMetricsTest, RejectNegativePosition)
{
    auto error = makeError(0.03, 0.04);

    error.position = -0.05;

    EXPECT_FALSE(metrics_.add(error));

    EXPECT_TRUE(metrics_.empty());
}

TEST_F(PoseErrorMetricsTest, RejectInvalidYaw)
{
    EXPECT_FALSE(metrics_.add(
        makeError(0.0, 0.0, PI + 0.01)
    ));

    EXPECT_FALSE(metrics_.add(
        makeError(0.0, 0.0, -PI - 0.01)
    ));

    EXPECT_TRUE(metrics_.empty());
}

TEST_F(PoseErrorMetricsTest, RejectInvalidAbsoluteYaw)
{
    auto error = makeError(0.0, 0.0, 0.1);

    error.absolute_yaw = -0.1;

    EXPECT_FALSE(metrics_.add(error));

    error.absolute_yaw = PI + 0.01;

    EXPECT_FALSE(metrics_.add(error));

    EXPECT_TRUE(metrics_.empty());
}

TEST_F(PoseErrorMetricsTest, RejectArithmeticOverflow)
{
    const double max_value =
        std::numeric_limits<double>::max();

    const auto error = makeError(
        max_value,
        0.0,
        0.0
    );

    ASSERT_TRUE(std::isfinite(error.position));

    EXPECT_FALSE(metrics_.add(error));

    EXPECT_TRUE(metrics_.empty());

    expectEqualSummaries(
        metrics_.getSummary(),
        PoseErrorSummary{}
    );
}

TEST_F(PoseErrorMetricsTest, PreserveStateOnFailure)
{
    ASSERT_TRUE(metrics_.add(
        makeError(0.0, 1e154, 0.1)
    ));

    const auto previous = metrics_.getSummary();

    const auto invalid = makeError(
        0.0,
        -1e154,
        0.2
    );

    ASSERT_TRUE(std::isfinite(invalid.position));

    ASSERT_TRUE(std::isfinite(
        invalid.lateral * invalid.lateral
    ));

    EXPECT_FALSE(metrics_.add(invalid));

    expectEqualSummaries(
        metrics_.getSummary(),
        previous
    );

    expectConsistentCounts(
        metrics_.getSummary(),
        1u
    );

    // Verify that valid updates remain possible.
    ASSERT_TRUE(metrics_.add(
        makeError(0.0, 1e154, 0.3)
    ));

    const auto summary = metrics_.getSummary();

    expectConsistentCounts(summary, 2u);

    EXPECT_NEAR(summary.yaw.mean, 0.2, EPSILON);

    EXPECT_DOUBLE_EQ(summary.yaw.last, 0.3);
}

TEST_F(PoseErrorMetricsTest, Reset)
{
    ASSERT_TRUE(metrics_.add(
        makeError(0.03, 0.04, 0.1)
    ));

    ASSERT_TRUE(metrics_.add(
        makeError(-0.02, 0.01, -0.2)
    ));

    metrics_.reset();

    EXPECT_TRUE(metrics_.empty());

    EXPECT_EQ(metrics_.count(), 0u);

    expectEqualSummaries(
        metrics_.getSummary(),
        PoseErrorSummary{}
    );

    // Start a new evaluation session.
    ASSERT_TRUE(metrics_.add(
        makeError(0.06, 0.08, 0.3)
    ));

    const auto summary = metrics_.getSummary();

    expectConsistentCounts(summary, 1u);

    EXPECT_NEAR(summary.position.mean, 0.1, EPSILON);

    EXPECT_NEAR(summary.longitudinal.mean, 0.06, EPSILON);
    EXPECT_NEAR(summary.lateral.mean, 0.08, EPSILON);
    EXPECT_NEAR(summary.yaw.mean, 0.3, EPSILON);

    EXPECT_DOUBLE_EQ(summary.position.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.longitudinal.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.lateral.variance, 0.0);
    EXPECT_DOUBLE_EQ(summary.yaw.variance, 0.0);
}