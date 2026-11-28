#include <gtest/gtest.h>

#include "evaluation/odometry_buffer.hpp"

#include <cstdint>
#include <stdexcept>

namespace
{
    rclcpp::Time makeTimestamp(std::int64_t nanoseconds)
    {
        return rclcpp::Time(
            nanoseconds,
            RCL_ROS_TIME
        );
    }

    nav_msgs::msg::Odometry makeMeasurement(
        std::int64_t nanoseconds,
        double x = 0.0)
    {
        nav_msgs::msg::Odometry msg;

        msg.header.stamp = makeTimestamp(nanoseconds);

        msg.header.frame_id = "odom";

        msg.child_frame_id = "base_root";

        msg.pose.pose.position.x = x;

        msg.pose.pose.orientation.w = 1.0;

        return msg;
    }
}

TEST(OdometryBufferTest, InvalidConfiguration)
{
    EXPECT_THROW(
        OdometryBuffer(0.0, 100),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryBuffer(-1.0, 100),
        std::invalid_argument
    );

    EXPECT_THROW(
        OdometryBuffer(5.0, 1),
        std::invalid_argument
    );
}

TEST(OdometryBufferTest, EmptyBuffer)
{
    OdometryBuffer buffer;

    EXPECT_TRUE(buffer.empty());

    EXPECT_EQ(buffer.size(), 0U);

    rclcpp::Time timestamp{0, 0, RCL_ROS_TIME};

    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    EXPECT_FALSE(buffer.getOldestTimestamp(timestamp));

    EXPECT_FALSE(buffer.getLatestTimestamp(timestamp));

    EXPECT_FALSE(
        buffer.getBoundingMeasurements(
            makeTimestamp(1000000000),
            before,
            after
        )
    );
}

TEST(OdometryBufferTest, OrderedInsertion)
{
    OdometryBuffer buffer;

    EXPECT_TRUE(buffer.push(makeMeasurement(1000000000)));

    EXPECT_TRUE(buffer.push(makeMeasurement(2000000000)));

    EXPECT_TRUE(buffer.push(makeMeasurement(3000000000)));

    EXPECT_EQ(buffer.size(), 3U);

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time latest{0, 0, RCL_ROS_TIME};

    ASSERT_TRUE(buffer.getOldestTimestamp(oldest));
    ASSERT_TRUE(buffer.getLatestTimestamp(latest));

    EXPECT_EQ(oldest.nanoseconds(), 1000000000LL);
    EXPECT_EQ(latest.nanoseconds(), 3000000000LL);
}

TEST(OdometryBufferTest, RejectDuplicateTimestamp)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(1000000000))
    );

    EXPECT_FALSE(
        buffer.push(makeMeasurement(1000000000))
    );

    EXPECT_EQ(buffer.size(), 1U);
}

TEST(OdometryBufferTest, RejectOutOfOrderMeasurement)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(2000000000))
    );

    EXPECT_FALSE(
        buffer.push(makeMeasurement(1000000000))
    );

    EXPECT_EQ(buffer.size(), 1U);
}

TEST(OdometryBufferTest, FindBoundingMeasurements)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(1000000000, 0.0))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(2000000000, 10.0))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(3000000000, 20.0))
    );

    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    ASSERT_TRUE(
        buffer.getBoundingMeasurements(
            makeTimestamp(1500000000),
            before,
            after
        )
    );

    EXPECT_EQ(
        rclcpp::Time(before.header.stamp).nanoseconds(),
        1000000000LL
    );

    EXPECT_EQ(
        rclcpp::Time(after.header.stamp).nanoseconds(),
        2000000000LL
    );

    EXPECT_DOUBLE_EQ(before.pose.pose.position.x, 0.0);

    EXPECT_DOUBLE_EQ(after.pose.pose.position.x, 10.0);
}

TEST(OdometryBufferTest, FindExactTimestamp)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(1000000000, 0.0))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(2000000000, 10.0))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(3000000000, 20.0))
    );

    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    ASSERT_TRUE(
        buffer.getBoundingMeasurements(
            makeTimestamp(2000000000),
            before,
            after
        )
    );

    EXPECT_DOUBLE_EQ(before.pose.pose.position.x, 10.0);

    EXPECT_DOUBLE_EQ(after.pose.pose.position.x, 10.0);

    EXPECT_EQ(before.header.stamp, after.header.stamp);
}

TEST(OdometryBufferTest, RejectTimestampOutsideBuffer)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(1000000000))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(2000000000))
    );

    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    EXPECT_FALSE(
        buffer.getBoundingMeasurements(
            makeTimestamp(500000000),
            before,
            after
        )
    );

    EXPECT_FALSE(
        buffer.getBoundingMeasurements(
            makeTimestamp(2500000000),
            before,
            after
        )
    );
}

TEST(OdometryBufferTest, FindBoundaryTimestamps)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(
        buffer.push(makeMeasurement(1000000000, 1.0))
    );

    ASSERT_TRUE(
        buffer.push(makeMeasurement(2000000000, 2.0))
    );

    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    ASSERT_TRUE(
        buffer.getBoundingMeasurements(
            makeTimestamp(1000000000),
            before,
            after
        )
    );

    EXPECT_DOUBLE_EQ(before.pose.pose.position.x, 1.0);
    EXPECT_DOUBLE_EQ(after.pose.pose.position.x, 1.0);

    ASSERT_TRUE(
        buffer.getBoundingMeasurements(
            makeTimestamp(2000000000),
            before,
            after
        )
    );

    EXPECT_DOUBLE_EQ(before.pose.pose.position.x, 2.0);
    EXPECT_DOUBLE_EQ(after.pose.pose.position.x, 2.0);
}

TEST(OdometryBufferTest, PruneByDuration)
{
    OdometryBuffer buffer(2.0, 100);

    ASSERT_TRUE(buffer.push(makeMeasurement(1000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(2000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(3000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(4000000000)));

    EXPECT_EQ(buffer.size(), 3U);

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};

    ASSERT_TRUE(buffer.getOldestTimestamp(oldest));

    EXPECT_EQ(oldest.nanoseconds(), 2000000000LL);
}

TEST(OdometryBufferTest, PruneByCapacity)
{
    OdometryBuffer buffer(10.0, 3);

    ASSERT_TRUE(buffer.push(makeMeasurement(1000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(2000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(3000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(4000000000)));

    EXPECT_EQ(buffer.size(), 3U);

    rclcpp::Time oldest{0, 0, RCL_ROS_TIME};

    ASSERT_TRUE(buffer.getOldestTimestamp(oldest));

    EXPECT_EQ(oldest.nanoseconds(), 2000000000LL);
}

TEST(OdometryBufferTest, ClearBuffer)
{
    OdometryBuffer buffer;

    ASSERT_TRUE(buffer.push(makeMeasurement(1000000000)));
    ASSERT_TRUE(buffer.push(makeMeasurement(2000000000)));

    buffer.clear();

    EXPECT_TRUE(buffer.empty());

    EXPECT_EQ(buffer.size(), 0U);

    EXPECT_TRUE(buffer.push(makeMeasurement(500000000)));

    EXPECT_EQ(buffer.size(), 1U);
}