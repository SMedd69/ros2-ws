#include "evaluation/odometry_synchronizer.hpp"

#include <algorithm>

OdometrySynchronizer::OdometrySynchronizer(
    double max_interpolation_gap)
    : interpolator_(max_interpolation_gap)
{
}

bool OdometrySynchronizer::getCommonTimeRange(
    const OdometryBuffer& ground_truth_buffer,
    const OdometryBuffer& odometry_buffer,
    const OdometryBuffer& localization_buffer,
    rclcpp::Time& oldest_timestamp,
    rclcpp::Time& latest_timestamp) const
{
    rclcpp::Time gt_oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time gt_latest{0, 0, RCL_ROS_TIME};

    rclcpp::Time odom_oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time odom_latest{0, 0, RCL_ROS_TIME};

    rclcpp::Time ekf_oldest{0, 0, RCL_ROS_TIME};
    rclcpp::Time ekf_latest{0, 0, RCL_ROS_TIME};

    if (!ground_truth_buffer.getOldestTimestamp(gt_oldest) ||
        !ground_truth_buffer.getLatestTimestamp(gt_latest) ||
        !odometry_buffer.getOldestTimestamp(odom_oldest) ||
        !odometry_buffer.getLatestTimestamp(odom_latest) ||
        !localization_buffer.getOldestTimestamp(ekf_oldest) ||
        !localization_buffer.getLatestTimestamp(ekf_latest))
    {
        return false;
    }

    const rclcpp::Time common_oldest = std::max({
        gt_oldest,
        odom_oldest,
        ekf_oldest
    });

    const rclcpp::Time common_latest = std::min({
        gt_latest,
        odom_latest,
        ekf_latest
    });

    if (common_oldest > common_latest)
    {
        return false;
    }

    oldest_timestamp = common_oldest;

    latest_timestamp = common_latest;

    return true;
}

bool OdometrySynchronizer::interpolateFromBuffer(
    const OdometryBuffer& buffer,
    const rclcpp::Time& timestamp,
    nav_msgs::msg::Odometry& result
) const
{
    nav_msgs::msg::Odometry before;
    nav_msgs::msg::Odometry after;

    if (!buffer.getBoundingMeasurements(
            timestamp,
            before,
            after))
    {
        return false;
    }

    return interpolator_.interpolate(
        before,
        after,
        timestamp,
        result
    );
}

bool OdometrySynchronizer::synchronize(
    const OdometryBuffer& ground_truth_buffer,
    const OdometryBuffer& odometry_buffer,
    const OdometryBuffer& localization_buffer,
    const rclcpp::Time& timestamp,
    SynchronizedSample& result) const
{
    if (timestamp.get_clock_type() != RCL_ROS_TIME)
    {
        return false;
    }

    rclcpp::Time oldest_timestamp{
        0, 0, RCL_ROS_TIME
    };

    rclcpp::Time latest_timestamp{
        0, 0, RCL_ROS_TIME
    };

    if (!getCommonTimeRange(
        ground_truth_buffer,
        odometry_buffer,
        localization_buffer,
        oldest_timestamp,
        latest_timestamp))
    {
        return false;
    }

    if (timestamp < oldest_timestamp ||
        timestamp > latest_timestamp)
    {
        return false;
    }

    SynchronizedSample sample;

    sample.timestamp = timestamp;

    // Ground Truth
    if (!interpolateFromBuffer(
        ground_truth_buffer,
        timestamp,
        sample.ground_truth))
    {
        return false;
    }

    // Odometry
    if (!interpolateFromBuffer(
        odometry_buffer,
        timestamp,
        sample.odometry))
    {
        return false;
    }

    // Localization
    if (!interpolateFromBuffer(
        localization_buffer,
        timestamp,
        sample.localization))
    {
        return false;
    }

    // Commit the synchronized sample only
    // when all three measurements are valid.
    result = sample;

    return true;
}