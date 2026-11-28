#include <gtest/gtest.h>

#include "evaluation/odometry_synchronizer.hpp"

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
    constexpr double EPSILON = 1e-9;

    constexpr std::int64_t T0 = 1000000000LL;
    constexpr std::int64_t T1 = 1100000000LL;
    constexpr std::int64_t TM = 1050000000LL;

    rclcpp::Time makeTimestamp(
        std::int64_t nanoseconds)
    {
        return rclcpp::Time(
            nanoseconds,
            RCL_ROS_TIME
        );
    }

    nav_msgs::msg::Odometry makeMeasurement(
        std::int64_t nanoseconds,
        double x = 0.0,
        const std::string& frame_id = "odom")
    {
        nav_msgs::msg::Odometry msg;

        msg.header.stamp =
            makeTimestamp(nanoseconds);

        msg.header.frame_id = frame_id;

        msg.child_frame_id = "base_root";

        msg.pose.pose.position.x = x;

        msg.pose.pose.orientation.w = 1.0;

        return msg;
    }
}

class OdometrySynchronizerTest : public ::testing::Test
{
protected:

    OdometryBuffer ground_truth_buffer_;

    OdometryBuffer odometry_buffer_;

    OdometryBuffer localization_buffer_;

    OdometrySynchronizer synchronizer_;

    SynchronizedSample result_;

    void populateBuffers()
    {
        ASSERT_TRUE(ground_truth_buffer_.push(
            makeMeasurement(T0, 0.0, "world")
        ));

        ASSERT_TRUE(ground_truth_buffer_.push(
            makeMeasurement(T1, 10.0, "world")
        ));

        ASSERT_TRUE(odometry_buffer_.push(
            makeMeasurement(T0, 0.0)
        ));

        ASSERT_TRUE(odometry_buffer_.push(
            makeMeasurement(T1, 12.0)
        ));

        ASSERT_TRUE(localization_buffer_.push(
            makeMeasurement(T0, 0.0)
        ));

        ASSERT_TRUE(localization_buffer_.push(
            makeMeasurement(T1, 11.0)
        ));
    }
};

TEST_F(OdometrySynchronizerTest, InvalidConfiguration)
{
    EXPECT_THROW(
        OdometrySynchronizer(0.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometrySynchronizer(-0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometrySynchronizer(
            std::numeric_limits<double>::quiet_NaN()
        ),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometrySynchronizer(
            std::numeric_limits<double>::infinity()
        ),
        std::invalid_argument
    );
}

TEST_F(OdometrySynchronizerTest, EmptyBuffers)
{
    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    EXPECT_FALSE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );
}

TEST_F(OdometrySynchronizerTest, MissingSource)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    localization_buffer_.clear();

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    EXPECT_FALSE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );
}

TEST_F(OdometrySynchronizerTest, CommonTimeRange)
{
    ASSERT_TRUE(ground_truth_buffer_.push(
        makeMeasurement(1000000000LL, 0.0, "world")
    ));

    ASSERT_TRUE(ground_truth_buffer_.push(
        makeMeasurement(1200000000LL, 0.0, "world")
    ));

    ASSERT_TRUE(odometry_buffer_.push(
        makeMeasurement(1025000000LL)
    ));

    ASSERT_TRUE(odometry_buffer_.push(
        makeMeasurement(1175000000LL)
    ));

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(1050000000LL)
    ));

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(1150000000LL)
    ));

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    ASSERT_TRUE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );

    EXPECT_EQ(
        oldest.nanoseconds(),
        1050000000LL
    );

    EXPECT_EQ(
        latest.nanoseconds(),
        1150000000LL
    );
}

TEST_F(OdometrySynchronizerTest, NoCommonTimeRange)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    localization_buffer_.clear();

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(2000000000LL)
    ));

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(2100000000LL)
    ));

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    EXPECT_FALSE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );
}

TEST_F(OdometrySynchronizerTest, SingleCommonTimestamp)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    localization_buffer_.clear();

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(T1, 11.0)
    ));

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(1200000000LL, 22.0)
    ));

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    ASSERT_TRUE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );

    EXPECT_EQ(oldest.nanoseconds(), T1);
    EXPECT_EQ(latest.nanoseconds(), T1);

    EXPECT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(T1),
            result_
        )
    );
}

TEST_F(OdometrySynchronizerTest, SynchronizeExactTimestamp)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    ASSERT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(T1),
            result_
        )
    );

    EXPECT_EQ(result_.timestamp.nanoseconds(), T1);

    EXPECT_DOUBLE_EQ(
        result_.ground_truth.pose.pose.position.x,
        10.0
    );

    EXPECT_DOUBLE_EQ(
        result_.odometry.pose.pose.position.x,
        12.0
    );

    EXPECT_DOUBLE_EQ(
        result_.localization.pose.pose.position.x,
        11.0
    );
}

TEST_F(
    OdometrySynchronizerTest,
    SynchronizeInterpolatedTimestamp)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    ASSERT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );

    EXPECT_EQ(result_.timestamp.nanoseconds(), TM);

    EXPECT_NEAR(
        result_.ground_truth.pose.pose.position.x,
        5.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry.pose.pose.position.x,
        6.0,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization.pose.pose.position.x,
        5.5,
        EPSILON
    );

    EXPECT_EQ(
        rclcpp::Time(
            result_.ground_truth.header.stamp
        ).nanoseconds(),
        TM
    );

    EXPECT_EQ(
        rclcpp::Time(
            result_.odometry.header.stamp
        ).nanoseconds(),
        TM
    );

    EXPECT_EQ(
        rclcpp::Time(
            result_.localization.header.stamp
        ).nanoseconds(),
        TM
    );
}

TEST_F(
    OdometrySynchronizerTest,
    SynchronizeDifferentFrequencies)
{
    constexpr std::int64_t START = 1000000000LL;
    constexpr std::int64_t MS = 1000000LL;

    // Ground Truth : 100 Hz.
    for (int i = 0; i <= 2; ++i)
    {
        ASSERT_TRUE(ground_truth_buffer_.push(
            makeMeasurement(
                START + i * 10 * MS,
                i * 0.002,
                "world"
            )
        ));
    }

    // Odometry : 1000 Hz.
    for (int i = 0; i <= 20; ++i)
    {
        ASSERT_TRUE(odometry_buffer_.push(
            makeMeasurement(
                START + i * MS,
                i * 0.00021
            )
        ));
    }

    // Localization : 100 Hz avec décalage de 2 ms.
    for (int i = 0; i <= 2; ++i)
    {
        const int offset_ms = 2 + i * 10;

        ASSERT_TRUE(localization_buffer_.push(
            makeMeasurement(
                START + offset_ms * MS,
                offset_ms * 0.000205
            )
        ));
    }

    const auto timestamp =
        makeTimestamp(START + 10 * MS);

    ASSERT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            timestamp,
            result_
        )
    );

    EXPECT_NEAR(
        result_.ground_truth.pose.pose.position.x,
        0.002,
        EPSILON
    );

    EXPECT_NEAR(
        result_.odometry.pose.pose.position.x,
        0.0021,
        EPSILON
    );

    EXPECT_NEAR(
        result_.localization.pose.pose.position.x,
        0.00205,
        EPSILON
    );

    EXPECT_EQ(result_.timestamp, timestamp);

    EXPECT_EQ(
        result_.ground_truth.header.stamp,
        result_.odometry.header.stamp
    );

    EXPECT_EQ(
        result_.odometry.header.stamp,
        result_.localization.header.stamp
    );
}

TEST_F(
    OdometrySynchronizerTest,
    PreserveReferenceFrames)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    ASSERT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );

    EXPECT_EQ(
        result_.ground_truth.header.frame_id,
        "world"
    );

    EXPECT_EQ(
        result_.odometry.header.frame_id,
        "odom"
    );

    EXPECT_EQ(
        result_.localization.header.frame_id,
        "odom"
    );

    EXPECT_EQ(
        result_.ground_truth.child_frame_id,
        "base_root"
    );

    EXPECT_EQ(
        result_.odometry.child_frame_id,
        "base_root"
    );

    EXPECT_EQ(
        result_.localization.child_frame_id,
        "base_root"
    );
}

TEST_F(
    OdometrySynchronizerTest,
    RejectTimestampOutsideRange)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(T0 - 1),
            result_
        )
    );

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(T1 + 1),
            result_
        )
    );
}

TEST_F(
    OdometrySynchronizerTest,
    RejectLargeInterpolationGap)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    localization_buffer_.clear();

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(1000000000LL)
    ));

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(2000000000LL)
    ));

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    // L'intersection temporelle existe.
    ASSERT_TRUE(
        synchronizer_.getCommonTimeRange(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            oldest,
            latest
        )
    );

    // Mais l'interpolation EKF est impossible.
    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );
}
TEST_F(
    OdometrySynchronizerTest,
    RejectInvalidMeasurement)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    localization_buffer_.clear();

    auto invalid = makeMeasurement(T0);

    invalid.pose.pose.position.x =
        std::numeric_limits<double>::quiet_NaN();

    ASSERT_TRUE(
        localization_buffer_.push(invalid)
    );

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(T1)
    ));

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );
}

TEST_F(
    OdometrySynchronizerTest,
    RejectDifferentClockType)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    const rclcpp::Time timestamp(
        TM,
        RCL_SYSTEM_TIME
    );

    EXPECT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            timestamp,
            result_
        )
    );
}

TEST_F(
    OdometrySynchronizerTest,
    PreserveResultOnFailure)
{
    ASSERT_NO_FATAL_FAILURE(populateBuffers());

    // Première synchronisation réussie.
    ASSERT_TRUE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(TM),
            result_
        )
    );

    const SynchronizedSample previous_result =
        result_;

    // Création d'une mesure EKF invalide.
    localization_buffer_.clear();

    auto invalid = makeMeasurement(T0);

    invalid.pose.pose.orientation.w = 0.0;

    ASSERT_TRUE(
        localization_buffer_.push(invalid)
    );

    ASSERT_TRUE(localization_buffer_.push(
        makeMeasurement(T1)
    ));

    // La nouvelle synchronisation doit échouer.
    ASSERT_FALSE(
        synchronizer_.synchronize(
            ground_truth_buffer_,
            odometry_buffer_,
            localization_buffer_,
            makeTimestamp(T0 + 25000000LL),
            result_
        )
    );

    // Le résultat précédent doit rester intact.
    EXPECT_EQ(
        result_.timestamp,
        previous_result.timestamp
    );

    EXPECT_EQ(
        result_.ground_truth,
        previous_result.ground_truth
    );

    EXPECT_EQ(
        result_.odometry,
        previous_result.odometry
    );

    EXPECT_EQ(
        result_.localization,
        previous_result.localization
    );
}