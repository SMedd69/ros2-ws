#include <gtest/gtest.h>

#include "evaluation/odometry_interpolator.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace
{
    constexpr double PI = 3.14159265358979323846;

    constexpr double EPSILON = 1e-9;

    constexpr std::int64_t T0 = 1000000000LL;
    constexpr std::int64_t T1 = 1100000000LL;
    constexpr std::int64_t TM = 1050000000LL;

    double radians(double degrees)
    {
        return degrees * PI / 180.0;
    }

    rclcpp::Time makeTimestamp(std::int64_t nanoseconds)
    {
        return rclcpp::Time(
            nanoseconds,
            RCL_ROS_TIME
        );
    }

    nav_msgs::msg::Odometry makeMeasurement(
        std::int64_t nanoseconds,
        double x = 0.0,
        double y = 0.0,
        double z = 0.0,
        double yaw = 0.0)
    {
        nav_msgs::msg::Odometry msg;

        msg.header.stamp = makeTimestamp(nanoseconds);

        msg.header.frame_id = "odom";

        msg.child_frame_id = "base_root";

        msg.pose.pose.position.x = x;
        msg.pose.pose.position.y = y;
        msg.pose.pose.position.z = z;

        tf2::Quaternion q;

        q.setRPY(0.0, 0.0, yaw);

        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        msg.pose.pose.orientation.w = q.w();

        return msg;
    }

    double extractYaw(
        const nav_msgs::msg::Odometry& msg)
    {
        const auto& orientation =
            msg.pose.pose.orientation;

        tf2::Quaternion q(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        );

        double roll;
        double pitch;
        double yaw;

        tf2::Matrix3x3(q).getRPY(
            roll,
            pitch,
            yaw
        );

        return yaw;
    }
}

TEST(OdometryInterpolatorTest, InvalidConfiguration)
{
    EXPECT_THROW(
        OdometryInterpolator(0.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryInterpolator(-0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryInterpolator(
            std::numeric_limits<double>::quiet_NaN()
        ),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryInterpolator(
            std::numeric_limits<double>::infinity()
        ),
        std::invalid_argument
    );
}

TEST(OdometryInterpolatorTest, InterpolatePosition)
{
    OdometryInterpolator interpolator;

    const auto before =
        makeMeasurement(T0, 0.0, 0.0, 0.0);

    const auto after =
        makeMeasurement(T1, 10.0, 20.0, 5.0);

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        result.pose.pose.position.x, 5.0, EPSILON
    );

    EXPECT_NEAR(
        result.pose.pose.position.y, 10.0, EPSILON
    );

    EXPECT_NEAR(
        result.pose.pose.position.z, 2.5, EPSILON
    );

    EXPECT_EQ(
        rclcpp::Time(result.header.stamp).nanoseconds(),
        TM
    );

    EXPECT_EQ(result.header.frame_id, "odom");

    EXPECT_EQ(result.child_frame_id, "base_root");
}

TEST(OdometryInterpolatorTest, InterpolateLinearVelocity)
{
    OdometryInterpolator interpolator;

    auto before = makeMeasurement(T0);
    auto after = makeMeasurement(T1);

    before.twist.twist.linear.x = 0.0;
    before.twist.twist.linear.y = -2.0;
    before.twist.twist.linear.z = 2.0;

    after.twist.twist.linear.x = 2.0;
    after.twist.twist.linear.y = 2.0;
    after.twist.twist.linear.z = 4.0;

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        result.twist.twist.linear.x, 1.0, EPSILON
    );

    EXPECT_NEAR(
        result.twist.twist.linear.y, 0.0, EPSILON
    );

    EXPECT_NEAR(
        result.twist.twist.linear.z, 3.0, EPSILON
    );
}

TEST(OdometryInterpolatorTest, InterpolateAngularVelocity)
{
    OdometryInterpolator interpolator;

    auto before = makeMeasurement(T0);
    auto after = makeMeasurement(T1);

    before.twist.twist.angular.x = -1.0;
    before.twist.twist.angular.y = 0.0;
    before.twist.twist.angular.z = 0.0;

    after.twist.twist.angular.x = 1.0;
    after.twist.twist.angular.y = 2.0;
    after.twist.twist.angular.z = 0.5;

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        result.twist.twist.angular.x, 0.0, EPSILON
    );

    EXPECT_NEAR(
        result.twist.twist.angular.y, 1.0, EPSILON
    );

    EXPECT_NEAR(
        result.twist.twist.angular.z, 0.25, EPSILON
    );
}

TEST(OdometryInterpolatorTest, InterpolateOrientation)
{
    OdometryInterpolator interpolator;

    const auto before =
        makeMeasurement(T0, 0.0, 0.0, 0.0, radians(0.0));

    const auto after =
        makeMeasurement(T1, 0.0, 0.0, 0.0, radians(90.0));

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        extractYaw(result),
        radians(45.0),
        EPSILON
    );
}

TEST(OdometryInterpolatorTest, ShortestRotationPath)
{
    OdometryInterpolator interpolator;

    const auto before =
        makeMeasurement(T0, 0.0, 0.0, 0.0, radians(170.0));

    const auto after =
        makeMeasurement(T1, 0.0, 0.0, 0.0, radians(-170.0));

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        std::abs(extractYaw(result)),
        PI,
        EPSILON
    );
}

TEST(OdometryInterpolatorTest, OppositeQuaternions)
{
    OdometryInterpolator interpolator;

    const auto before =
        makeMeasurement(T0, 0.0, 0.0, 0.0, radians(60.0));

    auto after = before;

    after.header.stamp = makeTimestamp(T1);

    auto& q = after.pose.pose.orientation;

    q.x = -q.x;
    q.y = -q.y;
    q.z = -q.z;
    q.w = -q.w;

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    EXPECT_NEAR(
        extractYaw(result),
        radians(60.0),
        EPSILON
    );
}

TEST(OdometryInterpolatorTest, NormalizeQuaternion)
{
    OdometryInterpolator interpolator;

    auto before =
        makeMeasurement(T0, 0.0, 0.0, 0.0, radians(0.0));

    auto after =
        makeMeasurement(T1, 0.0, 0.0, 0.0, radians(90.0));

    before.pose.pose.orientation.w *= 2.0;

    after.pose.pose.orientation.z *= 3.0;
    after.pose.pose.orientation.w *= 3.0;

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    const auto& q = result.pose.pose.orientation;

    const double norm = std::sqrt(
        q.x * q.x +
        q.y * q.y +
        q.z * q.z +
        q.w * q.w
    );

    EXPECT_NEAR(norm, 1.0, EPSILON);

    EXPECT_NEAR(
        extractYaw(result),
        radians(45.0),
        EPSILON
    );
}

TEST(OdometryInterpolatorTest, ExactTimestamp)
{
    OdometryInterpolator interpolator;

    const auto before = makeMeasurement(T0, 2.0);
    const auto after = makeMeasurement(T1, 8.0);

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(T0),
            result
        )
    );

    EXPECT_EQ(result, before);

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(T1),
            result
        )
    );

    EXPECT_EQ(result, after);
}

TEST(OdometryInterpolatorTest, IdenticalTimestamps)
{
    OdometryInterpolator interpolator;

    const auto measurement =
        makeMeasurement(T0, 5.0);

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            measurement,
            measurement,
            makeTimestamp(T0),
            result
        )
    );

    EXPECT_EQ(result, measurement);
}

TEST(OdometryInterpolatorTest, RejectExtrapolation)
{
    OdometryInterpolator interpolator;

    const auto before = makeMeasurement(T0);
    const auto after = makeMeasurement(T1);

    nav_msgs::msg::Odometry result;

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(T0 - 1),
            result
        )
    );

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(T1 + 1),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectLargeInterpolationGap)
{
    OdometryInterpolator interpolator(0.1);

    const auto before =
        makeMeasurement(1000000000LL);

    const auto after =
        makeMeasurement(2000000000LL);

    nav_msgs::msg::Odometry result;

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(1500000000LL),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectReversedTimestamps)
{
    OdometryInterpolator interpolator;

    const auto before = makeMeasurement(T1);
    const auto after = makeMeasurement(T0);

    nav_msgs::msg::Odometry result;

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectDifferentFrames)
{
    OdometryInterpolator interpolator;

    const auto before = makeMeasurement(T0);
    auto after = makeMeasurement(T1);

    nav_msgs::msg::Odometry result;

    after.header.frame_id = "world";

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    after.header.frame_id = "odom";
    after.child_frame_id = "base_link";

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectInvalidQuaternion)
{
    OdometryInterpolator interpolator;

    auto before = makeMeasurement(T0);
    const auto after = makeMeasurement(T1);

    auto& q = before.pose.pose.orientation;

    q.x = 0.0;
    q.y = 0.0;
    q.z = 0.0;
    q.w = 0.0;

    nav_msgs::msg::Odometry result;

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectNonFiniteValues)
{
    OdometryInterpolator interpolator;

    auto before = makeMeasurement(T0);
    const auto after = makeMeasurement(T1);

    nav_msgs::msg::Odometry result;

    before.pose.pose.position.x =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    before = makeMeasurement(T0);

    before.twist.twist.linear.x =
        std::numeric_limits<double>::infinity();

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    before = makeMeasurement(T0);

    before.pose.covariance[0] =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );
}

TEST(OdometryInterpolatorTest, RejectDifferentClockType)
{
    OdometryInterpolator interpolator;

    const auto before = makeMeasurement(T0);
    const auto after = makeMeasurement(T1);

    const rclcpp::Time timestamp(
        TM,
        RCL_SYSTEM_TIME
    );

    nav_msgs::msg::Odometry result;

    EXPECT_FALSE(
        interpolator.interpolate(
            before,
            after,
            timestamp,
            result
        )
    );
}

TEST(OdometryInterpolatorTest, InterpolateCovariances)
{
    OdometryInterpolator interpolator;

    auto before = makeMeasurement(T0);
    auto after = makeMeasurement(T1);

    for (std::size_t i = 0; i < 36; ++i)
    {
        before.pose.covariance[i] =
            static_cast<double>(i);

        after.pose.covariance[i] =
            static_cast<double>(i) + 2.0;

        before.twist.covariance[i] =
            static_cast<double>(i) + 4.0;

        after.twist.covariance[i] =
            static_cast<double>(i) + 8.0;
    }

    nav_msgs::msg::Odometry result;

    ASSERT_TRUE(
        interpolator.interpolate(
            before,
            after,
            makeTimestamp(TM),
            result
        )
    );

    for (std::size_t i = 0; i < 36; ++i)
    {
        EXPECT_NEAR(
            result.pose.covariance[i],
            static_cast<double>(i) + 1.0,
            EPSILON
        );

        EXPECT_NEAR(
            result.twist.covariance[i],
            static_cast<double>(i) + 6.0,
            EPSILON
        );
    }
}