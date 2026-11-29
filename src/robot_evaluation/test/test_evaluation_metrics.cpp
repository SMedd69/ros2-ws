#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

#include "evaluation/evaluation_metrics.hpp"
#include "evaluation/evaluation_report.hpp"
#include "evaluation/evaluation_sample.hpp"

namespace
{
    constexpr double PI =
        3.14159265358979323846;

    constexpr double EPSILON = 1e-9;

    double degreesToRadians(double degrees)
    {
        return degrees * PI / 180.0;
    }

    rclcpp::Time makeTimestamp(double seconds)
    {
        return rclcpp::Time(
            static_cast<std::int64_t>(
                std::llround(seconds * 1e9)
            ),
            RCL_ROS_TIME
        );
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

    EvaluationSample makeSample(
        double seconds,
        const PoseError& odometry_error = PoseError{},
        const PoseError& localization_error = PoseError{}
    )
    {
        EvaluationSample sample;

        sample.aligned_sample.timestamp =
            makeTimestamp(seconds);

        sample.aligned_sample.odometry = {
            odometry_error.x,
            odometry_error.y,
            odometry_error.yaw
        };

        sample.aligned_sample.localization = {
            localization_error.x,
            localization_error.y,
            localization_error.yaw
        };

        sample.odometry_error = odometry_error;

        sample.localization_error = localization_error;

        return sample;
    }

    void expectConsistentCounts(
        const EvaluationReport& report,
        std::uint64_t expected_count
    )
    {
        EXPECT_EQ(report.count, expected_count);

        const PoseErrorSummary* summaries[] = {
            &report.odometry,
            &report.localization
        };

        for (const auto* summary : summaries)
        {
            EXPECT_EQ(summary->count, expected_count);

            EXPECT_EQ(
                summary->position.count,
                expected_count
            );

            EXPECT_EQ(
                summary->longitudinal.count,
                expected_count
            );

            EXPECT_EQ(
                summary->lateral.count,
                expected_count
            );

            EXPECT_EQ(
                summary->yaw.count,
                expected_count
            );
        }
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

    void expectEqualPoseSummaries(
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

    void expectEqualReports(
        const EvaluationReport& actual,
        const EvaluationReport& expected
    )
    {
        EXPECT_EQ(actual.count, expected.count);

        EXPECT_EQ(
            actual.start_timestamp,
            expected.start_timestamp
        );

        EXPECT_EQ(
            actual.end_timestamp,
            expected.end_timestamp
        );

        EXPECT_DOUBLE_EQ(
            actual.duration,
            expected.duration
        );

        expectEqualPoseSummaries(
            actual.odometry,
            expected.odometry
        );

        expectEqualPoseSummaries(
            actual.localization,
            expected.localization
        );

        EXPECT_EQ(
            actual.improvement.position,
            expected.improvement.position
        );

        EXPECT_EQ(
            actual.improvement.longitudinal,
            expected.improvement.longitudinal
        );

        EXPECT_EQ(
            actual.improvement.lateral,
            expected.improvement.lateral
        );

        EXPECT_EQ(
            actual.improvement.yaw,
            expected.improvement.yaw
        );
    }
}

class EvaluationMetricsTest
    : public ::testing::Test
{
protected:

    EvaluationMetrics metrics_;
};

TEST_F(EvaluationMetricsTest, InitialState)
{
    EXPECT_TRUE(metrics_.empty());

    EXPECT_EQ(metrics_.count(), 0u);

    expectEqualReports(
        metrics_.getReport(),
        EvaluationReport{}
    );
}

TEST_F(EvaluationMetricsTest, SingleSample)
{
    const auto sample = makeSample(
        10.0,
        makeError(0.06, 0.08, 0.2),
        makeError(0.03, 0.04, 0.1)
    );

    ASSERT_TRUE(metrics_.add(sample));

    const auto report = metrics_.getReport();

    EXPECT_FALSE(metrics_.empty());

    expectConsistentCounts(report, 1u);

    EXPECT_EQ(
        report.start_timestamp,
        makeTimestamp(10.0)
    );

    EXPECT_EQ(
        report.end_timestamp,
        makeTimestamp(10.0)
    );

    EXPECT_DOUBLE_EQ(report.duration, 0.0);

    EXPECT_NEAR(
        report.odometry.position.rmse,
        0.1,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.position.rmse,
        0.05,
        EPSILON
    );

    ASSERT_TRUE(
        report.improvement.position.has_value()
    );

    EXPECT_NEAR(
        report.improvement.position.value(),
        50.0,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, ZeroErrors)
{
    for (int i = 0; i < 100; ++i)
    {
        ASSERT_TRUE(metrics_.add(
            makeSample(static_cast<double>(i))
        ));
    }

    const auto report = metrics_.getReport();

    expectConsistentCounts(report, 100u);

    EXPECT_DOUBLE_EQ(
        report.odometry.position.rmse,
        0.0
    );

    EXPECT_DOUBLE_EQ(
        report.localization.position.rmse,
        0.0
    );

    EXPECT_FALSE(report.improvement.position.has_value());
    EXPECT_FALSE(report.improvement.longitudinal.has_value());
    EXPECT_FALSE(report.improvement.lateral.has_value());
    EXPECT_FALSE(report.improvement.yaw.has_value());

    EXPECT_DOUBLE_EQ(report.duration, 99.0);
}

TEST_F(EvaluationMetricsTest, MultipleSamples)
{
    for (int i = 0; i < 5; ++i)
    {
        const double value =
            static_cast<double>(i) * 0.02;

        ASSERT_TRUE(metrics_.add(
            makeSample(
                10.0 + i,
                makeError(value),
                makeError(value * 0.5)
            )
        ));
    }

    const auto report = metrics_.getReport();

    expectConsistentCounts(report, 5u);

    EXPECT_NEAR(
        report.odometry.position.mean,
        0.04,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.position.mean,
        0.02,
        EPSILON
    );

    EXPECT_NEAR(
        report.odometry.position.rmse,
        std::sqrt(0.0024),
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.position.rmse,
        std::sqrt(0.0006),
        EPSILON
    );

    ASSERT_TRUE(report.improvement.position.has_value());

    EXPECT_NEAR(
        report.improvement.position.value(),
        50.0,
        EPSILON
    );

    EXPECT_DOUBLE_EQ(report.duration, 4.0);
}

TEST_F(EvaluationMetricsTest, IndependentEstimators)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(3.0, 4.0, 0.2),
            makeError(-1.0, 0.0, -0.1)
        )
    ));

    const auto report = metrics_.getReport();

    EXPECT_NEAR(
        report.odometry.position.mean,
        5.0,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.position.mean,
        1.0,
        EPSILON
    );

    EXPECT_NEAR(
        report.odometry.longitudinal.mean,
        3.0,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.longitudinal.mean,
        -1.0,
        EPSILON
    );

    EXPECT_NEAR(
        report.odometry.lateral.mean,
        4.0,
        EPSILON
    );

    EXPECT_DOUBLE_EQ(
        report.localization.lateral.mean,
        0.0
    );

    EXPECT_NEAR(report.odometry.yaw.mean, 0.2, EPSILON);

    EXPECT_NEAR(
        report.localization.yaw.mean,
        -0.1,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, ConsistentCounts)
{
    constexpr std::uint64_t SAMPLE_COUNT = 1000;

    for (std::uint64_t i = 1; i <= SAMPLE_COUNT; ++i)
    {
        const double value =
            static_cast<double>(i) * 0.001;

        ASSERT_TRUE(metrics_.add(
            makeSample(
                static_cast<double>(i) * 0.01,
                makeError(value, -value, 0.2),
                makeError(value * 0.5, 0.0, 0.1)
            )
        ));

        EXPECT_EQ(metrics_.count(), i);

        expectConsistentCounts(
            metrics_.getReport(),
            i
        );
    }
}

TEST_F(EvaluationMetricsTest, FinalErrors)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(1.0)
    ));

    const auto last = makeSample(
        2.0,
        makeError(0.06, 0.08, -0.2),
        makeError(0.03, 0.04, 0.1)
    );

    ASSERT_TRUE(metrics_.add(last));

    const auto report = metrics_.getReport();

    EXPECT_DOUBLE_EQ(
        report.odometry.position.last,
        last.odometry_error.position
    );

    EXPECT_DOUBLE_EQ(
        report.localization.position.last,
        last.localization_error.position
    );

    EXPECT_DOUBLE_EQ(
        report.odometry.yaw.last,
        last.odometry_error.yaw
    );

    EXPECT_DOUBLE_EQ(
        report.localization.yaw.last,
        last.localization_error.yaw
    );
}

TEST_F(EvaluationMetricsTest, ReportDoesNotModifyState)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.1),
            makeError(0.05)
        )
    ));

    const auto previous = metrics_.getReport();

    for (int i = 0; i < 100; ++i)
    {
        expectEqualReports(
            metrics_.getReport(),
            previous
        );
    }

    EXPECT_EQ(metrics_.count(), 1u);
}

TEST_F(EvaluationMetricsTest, PositiveImprovement)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.10),
            makeError(0.04)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement.position;

    ASSERT_TRUE(improvement.has_value());

    EXPECT_NEAR(improvement.value(), 60.0, EPSILON);
}

TEST_F(EvaluationMetricsTest, EqualPerformance)
{
    const auto error = makeError(0.03, 0.04, 0.1);

    ASSERT_TRUE(metrics_.add(
        makeSample(1.0, error, error)
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    ASSERT_TRUE(improvement.position.has_value());
    ASSERT_TRUE(improvement.longitudinal.has_value());
    ASSERT_TRUE(improvement.lateral.has_value());
    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_DOUBLE_EQ(improvement.position.value(), 0.0);

    EXPECT_DOUBLE_EQ(
        improvement.longitudinal.value(),
        0.0
    );

    EXPECT_DOUBLE_EQ(improvement.lateral.value(), 0.0);

    EXPECT_DOUBLE_EQ(improvement.yaw.value(), 0.0);
}

TEST_F(EvaluationMetricsTest, NegativeImprovement)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.10),
            makeError(0.15)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement.position;

    ASSERT_TRUE(improvement.has_value());

    EXPECT_NEAR(improvement.value(), -50.0, EPSILON);
}

TEST_F(
    EvaluationMetricsTest,
    ImprovementBelowMinusOneHundred
)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.10),
            makeError(0.30)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement.position;

    ASSERT_TRUE(improvement.has_value());

    EXPECT_NEAR(improvement.value(), -200.0, EPSILON);
}

TEST_F(EvaluationMetricsTest, PerfectLocalization)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.03, 0.04, 0.1),
            makeError()
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    ASSERT_TRUE(improvement.position.has_value());
    ASSERT_TRUE(improvement.longitudinal.has_value());
    ASSERT_TRUE(improvement.lateral.has_value());
    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_DOUBLE_EQ(improvement.position.value(), 100.0);

    EXPECT_DOUBLE_EQ(
        improvement.longitudinal.value(),
        100.0
    );

    EXPECT_DOUBLE_EQ(improvement.lateral.value(), 100.0);

    EXPECT_DOUBLE_EQ(improvement.yaw.value(), 100.0);
}

TEST_F(EvaluationMetricsTest, ZeroReferenceRmse)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(),
            makeError(0.03, 0.04, 0.1)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    EXPECT_FALSE(improvement.position.has_value());
    EXPECT_FALSE(improvement.longitudinal.has_value());
    EXPECT_FALSE(improvement.lateral.has_value());
    EXPECT_FALSE(improvement.yaw.has_value());
}

TEST_F(EvaluationMetricsTest, IndependentImprovements)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(
                0.04,
                0.03,
                degreesToRadians(10.0)
            ),
            makeError(
                0.02,
                0.06,
                degreesToRadians(2.0)
            )
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    ASSERT_TRUE(improvement.position.has_value());
    ASSERT_TRUE(improvement.longitudinal.has_value());
    ASSERT_TRUE(improvement.lateral.has_value());
    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_NEAR(
        improvement.longitudinal.value(),
        50.0,
        EPSILON
    );

    EXPECT_NEAR(
        improvement.lateral.value(),
        -100.0,
        EPSILON
    );

    EXPECT_NEAR(
        improvement.yaw.value(),
        80.0,
        EPSILON
    );

    const double expected_position_improvement =
        100.0 * (
            1.0 -
            std::hypot(0.02, 0.06) / 0.05
        );

    EXPECT_NEAR(
        improvement.position.value(),
        expected_position_improvement,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, TimestampRange)
{
    ASSERT_TRUE(metrics_.add(makeSample(10.0)));
    ASSERT_TRUE(metrics_.add(makeSample(10.5)));
    ASSERT_TRUE(metrics_.add(makeSample(12.0)));
    ASSERT_TRUE(metrics_.add(makeSample(15.0)));

    const auto report = metrics_.getReport();

    EXPECT_EQ(
        report.start_timestamp,
        makeTimestamp(10.0)
    );

    EXPECT_EQ(
        report.end_timestamp,
        makeTimestamp(15.0)
    );

    EXPECT_DOUBLE_EQ(report.duration, 5.0);

    expectConsistentCounts(report, 4u);
}

TEST_F(EvaluationMetricsTest, NanosecondPrecision)
{
    auto first = makeSample(100.0);

    auto second = makeSample(100.0);

    second.aligned_sample.timestamp = rclcpp::Time(
        first.aligned_sample.timestamp.nanoseconds() + 1,
        RCL_ROS_TIME
    );

    ASSERT_TRUE(metrics_.add(first));
    ASSERT_TRUE(metrics_.add(second));

    const auto report = metrics_.getReport();

    EXPECT_EQ(report.count, 2u);

    EXPECT_EQ(
        (
            report.end_timestamp -
            report.start_timestamp
        ).nanoseconds(),
        1
    );

    EXPECT_NEAR(report.duration, 1e-9, 1e-15);
}

TEST_F(EvaluationMetricsTest, RejectDuplicateTimestamp)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            10.0,
            makeError(0.1),
            makeError(0.05)
        )
    ));

    const auto previous = metrics_.getReport();

    EXPECT_FALSE(metrics_.add(
        makeSample(
            10.0,
            makeError(0.5),
            makeError(0.2)
        )
    ));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );
}

TEST_F(EvaluationMetricsTest, RejectOutOfOrderTimestamp)
{
    ASSERT_TRUE(metrics_.add(makeSample(10.0)));
    ASSERT_TRUE(metrics_.add(makeSample(11.0)));

    const auto previous = metrics_.getReport();

    EXPECT_FALSE(metrics_.add(
        makeSample(10.5)
    ));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );

    ASSERT_TRUE(metrics_.add(makeSample(12.0)));

    EXPECT_EQ(metrics_.count(), 3u);
}

TEST_F(EvaluationMetricsTest, RejectDifferentClockType)
{
    ASSERT_TRUE(metrics_.add(makeSample(1.0)));

    const auto previous = metrics_.getReport();

    auto sample = makeSample(2.0);

    sample.aligned_sample.timestamp =
        rclcpp::Time(2, 0, RCL_SYSTEM_TIME);

    EXPECT_FALSE(metrics_.add(sample));

    sample.aligned_sample.timestamp =
        rclcpp::Time(2, 0, RCL_STEADY_TIME);

    EXPECT_FALSE(metrics_.add(sample));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );
}

TEST_F(EvaluationMetricsTest, RejectInvalidOdometry)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.1),
            makeError(0.05)
        )
    ));

    const auto previous = metrics_.getReport();

    auto sample = makeSample(
        2.0,
        makeError(0.2),
        makeError(0.1)
    );

    sample.odometry_error.position =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(metrics_.add(sample));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );
}

TEST_F(EvaluationMetricsTest, RejectInvalidLocalization)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.1),
            makeError(0.05)
        )
    ));

    const auto previous = metrics_.getReport();

    auto sample = makeSample(
        2.0,
        makeError(0.2),
        makeError(0.1)
    );

    sample.localization_error.yaw =
        std::numeric_limits<double>::infinity();

    EXPECT_FALSE(metrics_.add(sample));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );

    // The rejected timestamp must remain available.
    ASSERT_TRUE(metrics_.add(
        makeSample(
            2.0,
            makeError(0.2),
            makeError(0.1)
        )
    ));

    expectConsistentCounts(
        metrics_.getReport(),
        2u
    );
}

TEST_F(EvaluationMetricsTest, RejectArithmeticOverflow)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.1),
            makeError(0.0, 1e154, 0.1)
        )
    ));

    const auto previous = metrics_.getReport();

    const auto invalid = makeSample(
        2.0,
        makeError(0.2),
        makeError(0.0, -1e154, 0.2)
    );

    ASSERT_TRUE(std::isfinite(
        invalid.localization_error.position
    ));

    EXPECT_FALSE(metrics_.add(invalid));

    expectEqualReports(
        metrics_.getReport(),
        previous
    );

    ASSERT_TRUE(metrics_.add(
        makeSample(
            2.0,
            makeError(0.3),
            makeError(0.0, 1e154, 0.3)
        )
    ));

    const auto report = metrics_.getReport();

    expectConsistentCounts(report, 2u);

    EXPECT_NEAR(
        report.odometry.position.mean,
        0.2,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.yaw.mean,
        0.2,
        EPSILON
    );

    EXPECT_DOUBLE_EQ(report.duration, 1.0);
}

TEST_F(EvaluationMetricsTest, RejectInvalidFirstSample)
{
    auto sample = makeSample(
        100.0,
        makeError(0.1),
        makeError(0.05)
    );

    sample.localization_error.position = -1.0;

    EXPECT_FALSE(metrics_.add(sample));

    EXPECT_TRUE(metrics_.empty());

    expectEqualReports(
        metrics_.getReport(),
        EvaluationReport{}
    );

    ASSERT_TRUE(metrics_.add(
        makeSample(1.0)
    ));

    const auto report = metrics_.getReport();

    EXPECT_EQ(report.count, 1u);

    EXPECT_EQ(
        report.start_timestamp,
        makeTimestamp(1.0)
    );

    EXPECT_EQ(
        report.end_timestamp,
        makeTimestamp(1.0)
    );
}

TEST_F(EvaluationMetricsTest, Reset)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            100.0,
            makeError(0.1),
            makeError(0.05)
        )
    ));

    ASSERT_TRUE(metrics_.add(
        makeSample(
            110.0,
            makeError(0.2),
            makeError(0.1)
        )
    ));

    metrics_.reset();

    EXPECT_TRUE(metrics_.empty());

    EXPECT_EQ(metrics_.count(), 0u);

    expectEqualReports(
        metrics_.getReport(),
        EvaluationReport{}
    );

    // Simulate a new session after a clock reset.
    ASSERT_TRUE(metrics_.add(
        makeSample(
            0.0,
            makeError(0.04),
            makeError(0.02)
        )
    ));

    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.04),
            makeError(0.02)
        )
    ));

    const auto report = metrics_.getReport();

    expectConsistentCounts(report, 2u);

    EXPECT_EQ(
        report.start_timestamp,
        makeTimestamp(0.0)
    );

    EXPECT_EQ(
        report.end_timestamp,
        makeTimestamp(1.0)
    );

    EXPECT_DOUBLE_EQ(report.duration, 1.0);

    EXPECT_NEAR(
        report.odometry.position.rmse,
        0.04,
        EPSILON
    );

    EXPECT_NEAR(
        report.localization.position.rmse,
        0.02,
        EPSILON
    );

    ASSERT_TRUE(report.improvement.position.has_value());

    EXPECT_NEAR(
        report.improvement.position.value(),
        50.0,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, InvalidLinearThreshold)
{
    EXPECT_THROW(
        EvaluationMetrics(0.0, 1e-4),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(-1.0, 1e-4),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(
            std::numeric_limits<double>::quiet_NaN(),
            1e-4
        ),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(
            std::numeric_limits<double>::infinity(),
            1e-4
        ),
        std::invalid_argument
    );
}

TEST_F(EvaluationMetricsTest, InvalidAngularThreshold)
{
    EXPECT_THROW(
        EvaluationMetrics(1e-4, 0.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(1e-4, -1.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(
            1e-4,
            std::numeric_limits<double>::quiet_NaN()
        ),
        std::invalid_argument
    );

    EXPECT_THROW(
        EvaluationMetrics(
            1e-4,
            std::numeric_limits<double>::infinity()
        ),
        std::invalid_argument
    );
}

TEST_F(EvaluationMetricsTest, NearZeroLinearReference)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(1e-10, 1e-10),
            makeError(1e-7, 1e-7)
        )
    ));

    const auto report = metrics_.getReport();

    EXPECT_FALSE(
        report.improvement.position.has_value()
    );

    EXPECT_FALSE(
        report.improvement.longitudinal.has_value()
    );

    EXPECT_FALSE(
        report.improvement.lateral.has_value()
    );

    expectConsistentCounts(report, 1u);
}

TEST_F(EvaluationMetricsTest, NearZeroAngularReference)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(0.0, 0.0, 1e-10),
            makeError(0.0, 0.0, 1e-6)
        )
    ));

    const auto report = metrics_.getReport();

    EXPECT_FALSE(
        report.improvement.yaw.has_value()
    );

    EXPECT_NEAR(
        report.odometry.yaw.rmse,
        1e-10,
        1e-15
    );

    EXPECT_NEAR(
        report.localization.yaw.rmse,
        1e-6,
        1e-15
    );
}

TEST_F(EvaluationMetricsTest, ReferenceBelowThreshold)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(5e-5, 0.0, 5e-5),
            makeError(2e-5, 0.0, 2e-5)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    EXPECT_FALSE(improvement.position.has_value());

    EXPECT_FALSE(
        improvement.longitudinal.has_value()
    );

    EXPECT_FALSE(improvement.yaw.has_value());
}

TEST_F(EvaluationMetricsTest, ReferenceAtThreshold)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(1e-4, 0.0, 1e-4),
            makeError(5e-5, 0.0, 5e-5)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    ASSERT_TRUE(improvement.position.has_value());

    ASSERT_TRUE(
        improvement.longitudinal.has_value()
    );

    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_NEAR(
        improvement.position.value(),
        50.0,
        EPSILON
    );

    EXPECT_NEAR(
        improvement.longitudinal.value(),
        50.0,
        EPSILON
    );

    EXPECT_NEAR(
        improvement.yaw.value(),
        50.0,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, ReferenceAboveThreshold)
{
    ASSERT_TRUE(metrics_.add(
        makeSample(
            1.0,
            makeError(2e-4, 0.0, 2e-4),
            makeError(3e-4, 0.0, 3e-4)
        )
    ));

    const auto improvement =
        metrics_.getReport().improvement;

    ASSERT_TRUE(improvement.position.has_value());

    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_NEAR(
        improvement.position.value(),
        -50.0,
        EPSILON
    );

    EXPECT_NEAR(
        improvement.yaw.value(),
        -50.0,
        EPSILON
    );
}

TEST_F(EvaluationMetricsTest, CustomThresholds)
{
    EvaluationMetrics metrics(
        0.01,
        0.001
    );

    ASSERT_TRUE(metrics.add(
        makeSample(
            1.0,
            makeError(0.005, 0.0, 0.01),
            makeError(0.0025, 0.0, 0.005)
        )
    ));

    const auto improvement =
        metrics.getReport().improvement;

    EXPECT_FALSE(improvement.position.has_value());

    EXPECT_FALSE(
        improvement.longitudinal.has_value()
    );

    ASSERT_TRUE(improvement.yaw.has_value());

    EXPECT_NEAR(
        improvement.yaw.value(),
        50.0,
        EPSILON
    );
}

TEST_F(
    EvaluationMetricsTest,
    ThresholdDoesNotAlterStatistics
)
{
    EvaluationMetrics low_threshold(
        1e-8,
        1e-8
    );

    EvaluationMetrics high_threshold(
        0.01,
        0.01
    );

    for (int i = 1; i <= 10; ++i)
    {
        const double value =
            static_cast<double>(i) * 1e-5;

        const auto sample = makeSample(
            static_cast<double>(i),
            makeError(value, value, value),
            makeError(
                value * 0.5,
                value * 0.5,
                value * 0.5
            )
        );

        ASSERT_TRUE(low_threshold.add(sample));

        ASSERT_TRUE(high_threshold.add(sample));
    }

    const auto low_report =
        low_threshold.getReport();

    const auto high_report =
        high_threshold.getReport();

    expectEqualPoseSummaries(
        low_report.odometry,
        high_report.odometry
    );

    expectEqualPoseSummaries(
        low_report.localization,
        high_report.localization
    );

    expectConsistentCounts(low_report, 10u);

    expectConsistentCounts(high_report, 10u);

    ASSERT_TRUE(
        low_report.improvement.position.has_value()
    );

    EXPECT_NEAR(
        low_report.improvement.position.value(),
        50.0,
        EPSILON
    );

    EXPECT_FALSE(
        high_report.improvement.position.has_value()
    );
}

TEST_F(
    EvaluationMetricsTest,
    ResetPreservesThresholds
)
{
    EvaluationMetrics metrics(
        0.01,
        0.001
    );

    const auto sample = makeSample(
        1.0,
        makeError(0.005, 0.0, 0.01),
        makeError(0.0025, 0.0, 0.005)
    );

    ASSERT_TRUE(metrics.add(sample));

    const auto previous =
        metrics.getReport();

    metrics.reset();

    EXPECT_TRUE(metrics.empty());

    EXPECT_EQ(metrics.count(), 0u);

    ASSERT_TRUE(metrics.add(sample));

    expectEqualReports(
        metrics.getReport(),
        previous
    );
}

