#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <tf2/LinearMath/Quaternion.h>

#include "evaluation/odometry_aligner.hpp"
#include "evaluation/synchronized_sample.hpp"
#include "evaluation/aligned_sample.hpp"

namespace
{

constexpr double PI =
    3.14159265358979323846;

constexpr double EPSILON = 1e-9;

constexpr double AXLE_OFFSET = 0.08;

rclcpp::Time makeTimestamp(
    int64_t nanoseconds
)
{
    return rclcpp::Time(
        nanoseconds,
        RCL_ROS_TIME
    );
}

nav_msgs::msg::Odometry makeMeasurement(
    const rclcpp::Time& timestamp,
    const std::string& frame_id,
    double x = 0.0,
    double y = 0.0,
    double yaw = 0.0,
    double z = 0.0,
    double roll = 0.0,
    double pitch = 0.0
)
{
    nav_msgs::msg::Odometry measurement;

    measurement.header.stamp = timestamp;

    measurement.header.frame_id = frame_id;

    measurement.child_frame_id = "base_root";

    measurement.pose.pose.position.x = x;

    measurement.pose.pose.position.y = y;

    measurement.pose.pose.position.z = z;

    tf2::Quaternion quaternion;

    quaternion.setRPY(
        roll,
        pitch,
        yaw
    );

    measurement.pose.pose.orientation.x =
        quaternion.x();

    measurement.pose.pose.orientation.y =
        quaternion.y();

    measurement.pose.pose.orientation.z =
        quaternion.z();

    measurement.pose.pose.orientation.w =
        quaternion.w();

    return measurement;
}

SynchronizedSample makeSample(
    int64_t nanoseconds
)
{
    SynchronizedSample sample;

    sample.timestamp =
        makeTimestamp(nanoseconds);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        AXLE_OFFSET
    );

    sample.odometry = makeMeasurement(
        sample.timestamp,
        "odom"
    );

    sample.localization = makeMeasurement(
        sample.timestamp,
        "odom"
    );

    return sample;
}

void expectPose(
    const Pose2D& pose,
    double x,
    double y,
    double yaw
)
{
    EXPECT_NEAR(pose.x, x, EPSILON);

    EXPECT_NEAR(pose.y, y, EPSILON);

    EXPECT_NEAR(pose.yaw, yaw, EPSILON);
}

}

class OdometryAlignerTest
    : public ::testing::Test
{
protected:

    OdometryAligner aligner_;

    SynchronizedSample initial_sample_ =
        makeSample(1000000000LL);

    AlignedSample result_;
};

TEST_F(
    OdometryAlignerTest,
    InvalidConfiguration
)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double infinity =
        std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        OdometryAligner(nan, 0.0, 0.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryAligner(0.0, infinity, 0.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryAligner(0.0, 0.0, nan),
        std::invalid_argument
    );
}

TEST_F(
    OdometryAlignerTest,
    InitialState
)
{
    EXPECT_FALSE(
        aligner_.isInitialized()
    );
}

TEST_F(
    OdometryAlignerTest,
    Initialize
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    EXPECT_TRUE(
        aligner_.isInitialized()
    );
}

TEST_F(
    OdometryAlignerTest,
    AlignBeforeInitialization
)
{
    EXPECT_FALSE(
        aligner_.align(
            initial_sample_,
            result_
        )
    );
}

TEST_F(
    OdometryAlignerTest,
    AlignInitialSample
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    ASSERT_TRUE(
        aligner_.align(
            initial_sample_,
            result_
        )
    );

    expectPose(result_.ground_truth, 0.0, 0.0, 0.0);

    expectPose(result_.odometry, 0.0, 0.0, 0.0);

    expectPose(result_.localization, 0.0, 0.0, 0.0);

    EXPECT_EQ(
        result_.timestamp.nanoseconds(),
        initial_sample_.timestamp.nanoseconds()
    );
}

TEST_F(
    OdometryAlignerTest,
    DoubleInitialization
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto second_sample =
        makeSample(2000000000LL);

    second_sample.odometry.pose.pose.position.x =
        10.0;

    EXPECT_FALSE(
        aligner_.initialize(second_sample)
    );

    ASSERT_TRUE(
        aligner_.align(
            second_sample,
            result_
        )
    );

    EXPECT_NEAR(
        result_.odometry.x,
        10.0,
        EPSILON
    );
}

TEST_F(
    OdometryAlignerTest,
    StraightTranslation
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth.pose.pose.position.x =
        2.0 + AXLE_OFFSET;

    sample.odometry.pose.pose.position.x =
        2.0;

    sample.localization.pose.pose.position.x =
        2.0;

    ASSERT_TRUE(
        aligner_.align(sample, result_)
    );

    expectPose(result_.ground_truth, 2.0, 0.0, 0.0);

    expectPose(result_.odometry, 2.0, 0.0, 0.0);

    expectPose(result_.localization, 2.0, 0.0, 0.0);
}

TEST_F(
    OdometryAlignerTest,
    DifferentOrigins
)
{
    initial_sample_.ground_truth =
        makeMeasurement(
            initial_sample_.timestamp,
            "world",
            10.0 + AXLE_OFFSET,
            5.0
        );

    initial_sample_.odometry =
        makeMeasurement(
            initial_sample_.timestamp,
            "odom",
            -3.0,
            8.0
        );

    initial_sample_.localization =
        makeMeasurement(
            initial_sample_.timestamp,
            "odom",
            20.0,
            -7.0
        );

    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        12.0 + AXLE_OFFSET,
        5.0
    );

    sample.odometry = makeMeasurement(
        sample.timestamp,
        "odom",
        -1.0,
        8.0
    );

    sample.localization = makeMeasurement(
        sample.timestamp,
        "odom",
        22.0,
        -7.0
    );

    ASSERT_TRUE(
        aligner_.align(sample, result_)
    );

    expectPose(result_.ground_truth, 2.0, 0.0, 0.0);

    expectPose(result_.odometry, 2.0, 0.0, 0.0);

    expectPose(result_.localization, 2.0, 0.0, 0.0);
}

TEST_F(
    OdometryAlignerTest,
    DifferentInitialOrientations
)
{
    initial_sample_.ground_truth =
        makeMeasurement(
            initial_sample_.timestamp,
            "world",
            0.0,
            AXLE_OFFSET,
            PI / 2.0
        );

    initial_sample_.odometry =
        makeMeasurement(
            initial_sample_.timestamp,
            "odom"
        );

    initial_sample_.localization =
        makeMeasurement(
            initial_sample_.timestamp,
            "odom",
            0.0,
            0.0,
            PI
        );

    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        0.0,
        2.0 + AXLE_OFFSET,
        PI / 2.0
    );

    sample.odometry = makeMeasurement(
        sample.timestamp,
        "odom",
        2.0,
        0.0
    );

    sample.localization = makeMeasurement(
        sample.timestamp,
        "odom",
        -2.0,
        0.0,
        PI
    );

    ASSERT_TRUE(
        aligner_.align(sample, result_)
    );

    expectPose(result_.ground_truth, 2.0, 0.0, 0.0);

    expectPose(result_.odometry, 2.0, 0.0, 0.0);

    expectPose(result_.localization, 2.0, 0.0, 0.0);
}

TEST_F(
    OdometryAlignerTest,
    PureRotation
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    for (int degrees = 0;
         degrees <= 360;
         degrees += 15)
    {
        const double yaw =
            degrees * PI / 180.0;

        auto sample = makeSample(
            2000000000LL +
            degrees * 1000000LL
        );

        sample.ground_truth = makeMeasurement(
            sample.timestamp,
            "world",
            AXLE_OFFSET * std::cos(yaw),
            AXLE_OFFSET * std::sin(yaw),
            yaw
        );

        sample.odometry = makeMeasurement(
            sample.timestamp,
            "odom",
            0.0,
            0.0,
            yaw
        );

        sample.localization = makeMeasurement(
            sample.timestamp,
            "odom",
            0.0,
            0.0,
            yaw
        );

        ASSERT_TRUE(
            aligner_.align(sample, result_)
        ) << "Angle: " << degrees;

        const double expected_yaw =
            std::atan2(
                std::sin(yaw),
                std::cos(yaw)
            );

        expectPose(
            result_.ground_truth,
            0.0,
            0.0,
            expected_yaw
        );

        expectPose(
            result_.odometry,
            0.0,
            0.0,
            expected_yaw
        );

        expectPose(
            result_.localization,
            0.0,
            0.0,
            expected_yaw
        );
    }
}

TEST_F(
    OdometryAlignerTest,
    InclinedChassis
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    const double pitch =
        PI / 6.0;

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        AXLE_OFFSET * std::cos(pitch),
        0.0,
        0.0,
        -AXLE_OFFSET * std::sin(pitch),
        0.0,
        pitch
    );

    ASSERT_TRUE(
        aligner_.align(sample, result_)
    );

    expectPose(
        result_.ground_truth,
        0.0,
        0.0,
        0.0
    );
}

TEST_F(
    OdometryAlignerTest,
    CustomOffset
)
{
    OdometryAligner custom_aligner(
        -0.15,
        0.04,
        0.02
    );

    ASSERT_TRUE(
        custom_aligner.initialize(
            initial_sample_
        )
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        AXLE_OFFSET - 0.11,
        0.19,
        PI / 2.0
    );

    sample.odometry = makeMeasurement(
        sample.timestamp,
        "odom",
        0.0,
        0.0,
        PI / 2.0
    );

    sample.localization = sample.odometry;

    ASSERT_TRUE(
        custom_aligner.align(
            sample,
            result_
        )
    );

    expectPose(
        result_.ground_truth,
        0.0,
        0.0,
        PI / 2.0
    );
}

TEST_F(
    OdometryAlignerTest,
    AngleNormalization
)
{
    OdometryAligner zero_offset_aligner(
        0.0,
        0.0,
        0.0
    );

    const double initial_yaw =
        179.0 * PI / 180.0;

    const double final_yaw =
        -179.0 * PI / 180.0;

    initial_sample_.ground_truth =
        makeMeasurement(
            initial_sample_.timestamp,
            "world",
            0.0,
            0.0,
            initial_yaw
        );

    initial_sample_.odometry =
        makeMeasurement(
            initial_sample_.timestamp,
            "odom",
            0.0,
            0.0,
            initial_yaw
        );

    initial_sample_.localization =
        initial_sample_.odometry;

    ASSERT_TRUE(
        zero_offset_aligner.initialize(
            initial_sample_
        )
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth = makeMeasurement(
        sample.timestamp,
        "world",
        0.0,
        0.0,
        final_yaw
    );

    sample.odometry = makeMeasurement(
        sample.timestamp,
        "odom",
        0.0,
        0.0,
        final_yaw
    );

    sample.localization = sample.odometry;

    ASSERT_TRUE(
        zero_offset_aligner.align(
            sample,
            result_
        )
    );

    const double expected_yaw =
        2.0 * PI / 180.0;

    expectPose(
        result_.ground_truth,
        0.0,
        0.0,
        expected_yaw
    );

    expectPose(
        result_.odometry,
        0.0,
        0.0,
        expected_yaw
    );

    expectPose(
        result_.localization,
        0.0,
        0.0,
        expected_yaw
    );
}

TEST_F(
    OdometryAlignerTest,
    InvalidQuaternion
)
{
    auto invalid_sample =
        initial_sample_;

    auto& quaternion =
        invalid_sample.ground_truth.pose.pose.orientation;

    quaternion.x = 0.0;
    quaternion.y = 0.0;
    quaternion.z = 0.0;
    quaternion.w = 0.0;

    EXPECT_FALSE(
        aligner_.initialize(invalid_sample)
    );

    EXPECT_FALSE(
        aligner_.isInitialized()
    );

    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    EXPECT_FALSE(
        aligner_.align(
            invalid_sample,
            result_
        )
    );
}

TEST_F(
    OdometryAlignerTest,
    NonFinitePosition
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.odometry.pose.pose.position.x =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );
}

TEST_F(
    OdometryAlignerTest,
    InvalidTimestamp
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.localization.header.stamp =
        makeTimestamp(2100000000LL);

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );
}

TEST_F(
    OdometryAlignerTest,
    InvalidFrame
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(2000000000LL);

    sample.ground_truth.header.frame_id =
        "map";

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );

    sample.ground_truth.header.frame_id =
        "world";

    sample.odometry.child_frame_id =
        "unknown_frame";

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );
}

TEST_F(
    OdometryAlignerTest,
    TimestampBeforeOrigin
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    auto sample =
        makeSample(500000000LL);

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );
}

TEST_F(
    OdometryAlignerTest,
    PreserveResultOnFailure
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    result_.timestamp =
        makeTimestamp(5000000000LL);

    result_.ground_truth =
        Pose2D{1.0, 2.0, 0.1};

    result_.odometry =
        Pose2D{3.0, 4.0, 0.2};

    result_.localization =
        Pose2D{5.0, 6.0, 0.3};

    auto sample =
        makeSample(2000000000LL);

    sample.localization.pose.pose.position.x =
        std::numeric_limits<double>::infinity();

    EXPECT_FALSE(
        aligner_.align(sample, result_)
    );

    expectPose(
        result_.ground_truth,
        1.0,
        2.0,
        0.1
    );

    expectPose(
        result_.odometry,
        3.0,
        4.0,
        0.2
    );

    expectPose(
        result_.localization,
        5.0,
        6.0,
        0.3
    );

    EXPECT_EQ(
        result_.timestamp.nanoseconds(),
        5000000000LL
    );
}

TEST_F(
    OdometryAlignerTest,
    Reset
)
{
    ASSERT_TRUE(
        aligner_.initialize(initial_sample_)
    );

    aligner_.reset();

    EXPECT_FALSE(
        aligner_.isInitialized()
    );

    EXPECT_FALSE(
        aligner_.align(
            initial_sample_,
            result_
        )
    );

    auto new_sample =
        makeSample(500000000LL);

    new_sample.ground_truth.pose.pose.position.x =
        10.0;

    new_sample.odometry.pose.pose.position.x =
        20.0;

    new_sample.localization.pose.pose.position.x =
        30.0;

    ASSERT_TRUE(
        aligner_.initialize(new_sample)
    );

    ASSERT_TRUE(
        aligner_.align(
            new_sample,
            result_
        )
    );

    expectPose(result_.ground_truth, 0.0, 0.0, 0.0);

    expectPose(result_.odometry, 0.0, 0.0, 0.0);

    expectPose(result_.localization, 0.0, 0.0, 0.0);
}