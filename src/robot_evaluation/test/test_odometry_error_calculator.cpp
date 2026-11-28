#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "evaluation/aligned_sample.hpp"
#include "evaluation/evaluation_sample.hpp"
#include "evaluation/odometry_error_calculator.hpp"

namespace
{
    constexpr double PI =
        3.14159265358979323846;

    constexpr double EPSILON = 1e-9;

    double degreesToRadians(double degrees)
    {
        return degrees * PI / 180.0;
    }

    AlignedSample makeSample(
        std::int64_t nanoseconds = 1000000000LL
    )
    {
        AlignedSample sample;

        sample.timestamp = rclcpp::Time(
            nanoseconds,
            RCL_ROS_TIME
        );

        return sample;
    }

    void expectZeroError(
        const PoseError& error
    )
    {
        EXPECT_NEAR(error.x, 0.0, EPSILON);
        EXPECT_NEAR(error.y, 0.0, EPSILON);
        EXPECT_NEAR(error.position, 0.0, EPSILON);
        EXPECT_NEAR(error.longitudinal, 0.0, EPSILON);
        EXPECT_NEAR(error.lateral, 0.0, EPSILON);
        EXPECT_NEAR(error.yaw, 0.0, EPSILON);
        EXPECT_NEAR(error.absolute_yaw, 0.0, EPSILON);
    }
}

class OdometryErrorCalculatorTest
    : public ::testing::Test
{
protected:

    OdometryErrorCalculator calculator_;

    AlignedSample sample_ = makeSample();

    EvaluationSample result_;
};

TEST_F(OdometryErrorCalculatorTest, ZeroError)
{
    sample_.ground_truth = {
        2.0,
        3.0,
        degreesToRadians(45.0)
    };

    sample_.odometry = sample_.ground_truth;

    sample_.localization = sample_.ground_truth;

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    expectZeroError(result_.odometry_error);

    expectZeroError(result_.localization_error);
}

TEST_F(OdometryErrorCalculatorTest, CartesianErrors)
{
    sample_.ground_truth = {2.0, 3.0, 0.0};

    sample_.odometry = {2.5, 2.8, 0.0};

    sample_.localization = {1.8, 3.1, 0.0};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.x,
        0.5,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.y,
        -0.2,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.x,
        -0.2,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.y,
        0.1,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    EuclideanPositionError
)
{
    sample_.odometry = {3.0, 4.0, 0.0};

    sample_.localization = {-3.0, -4.0, 0.0};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.position,
        5.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.position,
        5.0,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    PositiveYawError
)
{
    sample_.ground_truth.yaw =
        degreesToRadians(30.0);

    sample_.odometry.yaw =
        degreesToRadians(45.0);

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.yaw,
        degreesToRadians(15.0),
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.absolute_yaw,
        degreesToRadians(15.0),
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    NegativeYawError
)
{
    sample_.ground_truth.yaw =
        degreesToRadians(45.0);

    sample_.odometry.yaw =
        degreesToRadians(30.0);

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.yaw,
        degreesToRadians(-15.0),
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.absolute_yaw,
        degreesToRadians(15.0),
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    PositiveAngleWrap
)
{
    sample_.ground_truth.yaw =
        degreesToRadians(179.0);

    sample_.odometry.yaw =
        degreesToRadians(-179.0);

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.yaw,
        degreesToRadians(2.0),
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    NegativeAngleWrap
)
{
    sample_.ground_truth.yaw =
        degreesToRadians(-179.0);

    sample_.odometry.yaw =
        degreesToRadians(179.0);

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.yaw,
        degreesToRadians(-2.0),
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    EquivalentOrientations
)
{
    sample_.ground_truth.yaw =
        degreesToRadians(45.0);

    sample_.odometry.yaw =
        degreesToRadians(405.0);

    sample_.localization.yaw =
        degreesToRadians(-315.0);

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.yaw,
        0.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.yaw,
        0.0,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    LongitudinalError
)
{
    sample_.ground_truth = {0.0, 0.0, 0.0};

    sample_.odometry = {2.0, 0.0, 0.0};

    sample_.localization = {-2.0, 0.0, 0.0};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.longitudinal,
        2.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.longitudinal,
        -2.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.lateral,
        0.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.lateral,
        0.0,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    LateralError
)
{
    sample_.ground_truth = {0.0, 0.0, 0.0};

    sample_.odometry = {0.0, 2.0, 0.0};

    sample_.localization = {0.0, -2.0, 0.0};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.lateral,
        2.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.lateral,
        -2.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.longitudinal,
        0.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.longitudinal,
        0.0,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    RotatedReferenceFrame
)
{
    sample_.ground_truth = {
        0.0,
        0.0,
        PI / 2.0
    };

    sample_.odometry = {
        1.0,
        2.0,
        PI / 2.0
    };

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.longitudinal,
        2.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.lateral,
        -1.0,
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    ProjectionNormInvariant
)
{
    sample_.odometry.x = 3.0;
    sample_.odometry.y = 4.0;

    for (int angle = -180; angle <= 180; ++angle)
    {
        SCOPED_TRACE(angle);

        sample_.ground_truth.yaw =
            degreesToRadians(angle);

        ASSERT_TRUE(
            calculator_.calculate(sample_, result_)
        );

        const auto& error =
            result_.odometry_error;

        const double projected_norm =
            std::hypot(
                error.longitudinal,
                error.lateral
            );

        EXPECT_NEAR(
            projected_norm,
            error.position,
            EPSILON
        );

        EXPECT_NEAR(
            projected_norm,
            5.0,
            EPSILON
        );
    }
}

TEST_F(
    OdometryErrorCalculatorTest,
    IndependentEstimates
)
{
    sample_.ground_truth = {1.0, 2.0, 0.0};

    sample_.odometry = {
        4.0,
        6.0,
        degreesToRadians(20.0)
    };

    sample_.localization = {
        1.0,
        3.0,
        degreesToRadians(5.0)
    };

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    EXPECT_NEAR(
        result_.odometry_error.position,
        5.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.position,
        1.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry_error.absolute_yaw,
        degreesToRadians(20.0),
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization_error.absolute_yaw,
        degreesToRadians(5.0),
        EPSILON
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    PreserveAlignedSample
)
{
    sample_.timestamp = rclcpp::Time(
        1234567890LL,
        RCL_ROS_TIME
    );

    sample_.ground_truth = {1.0, 2.0, 0.3};
    sample_.odometry = {4.0, 5.0, 0.6};
    sample_.localization = {7.0, 8.0, 0.9};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    const auto& aligned =
        result_.aligned_sample;

    EXPECT_EQ(
        aligned.timestamp,
        sample_.timestamp
    );

    EXPECT_DOUBLE_EQ(aligned.ground_truth.x, 1.0);
    EXPECT_DOUBLE_EQ(aligned.ground_truth.y, 2.0);
    EXPECT_DOUBLE_EQ(aligned.ground_truth.yaw, 0.3);

    EXPECT_DOUBLE_EQ(aligned.odometry.x, 4.0);
    EXPECT_DOUBLE_EQ(aligned.odometry.y, 5.0);
    EXPECT_DOUBLE_EQ(aligned.odometry.yaw, 0.6);

    EXPECT_DOUBLE_EQ(aligned.localization.x, 7.0);
    EXPECT_DOUBLE_EQ(aligned.localization.y, 8.0);
    EXPECT_DOUBLE_EQ(aligned.localization.yaw, 0.9);
}

TEST_F(
    OdometryErrorCalculatorTest,
    RejectInvalidGroundTruth
)
{
    sample_.ground_truth.x =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(
        calculator_.calculate(sample_, result_)
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    RejectInvalidOdometry
)
{
    sample_.odometry.y =
        std::numeric_limits<double>::infinity();

    EXPECT_FALSE(
        calculator_.calculate(sample_, result_)
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    RejectInvalidLocalization
)
{
    sample_.localization.yaw =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(
        calculator_.calculate(sample_, result_)
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    RejectDifferentClockType
)
{
    sample_.timestamp = rclcpp::Time(
        1000000000LL,
        RCL_SYSTEM_TIME
    );

    EXPECT_FALSE(
        calculator_.calculate(sample_, result_)
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    RejectArithmeticOverflow
)
{
    const double max_value =
        std::numeric_limits<double>::max();

    sample_.ground_truth.x = -max_value;

    sample_.odometry.x = max_value;

    EXPECT_FALSE(
        calculator_.calculate(sample_, result_)
    );
}

TEST_F(
    OdometryErrorCalculatorTest,
    PreserveResultOnFailure
)
{
    sample_.odometry = {3.0, 4.0, 0.0};

    sample_.localization = {1.0, 0.0, 0.0};

    ASSERT_TRUE(
        calculator_.calculate(sample_, result_)
    );

    const EvaluationSample previous_result =
        result_;

    AlignedSample invalid_sample =
        makeSample(2000000000LL);

    invalid_sample.odometry = {10.0, 20.0, 0.0};

    const double max_value =
        std::numeric_limits<double>::max();

    invalid_sample.ground_truth.x = -max_value;

    invalid_sample.odometry.x = -max_value;

    invalid_sample.localization.x = max_value;

    ASSERT_FALSE(
        calculator_.calculate(
            invalid_sample,
            result_
        )
    );

    EXPECT_EQ(
        result_.aligned_sample.timestamp,
        previous_result.aligned_sample.timestamp
    );

    EXPECT_DOUBLE_EQ(
        result_.aligned_sample.odometry.x,
        previous_result.aligned_sample.odometry.x
    );

    EXPECT_DOUBLE_EQ(
        result_.aligned_sample.localization.x,
        previous_result.aligned_sample.localization.x
    );

    EXPECT_DOUBLE_EQ(
        result_.odometry_error.position,
        previous_result.odometry_error.position
    );

    EXPECT_DOUBLE_EQ(
        result_.localization_error.position,
        previous_result.localization_error.position
    );

    EXPECT_DOUBLE_EQ(
        result_.odometry_error.x,
        previous_result.odometry_error.x
    );

    EXPECT_DOUBLE_EQ(
        result_.localization_error.x,
        previous_result.localization_error.x
    );
}