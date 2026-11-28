#ifndef ROBOT_EVALUATION__ODOMETRY_SYNCHRONIZER_HPP_
#define ROBOT_EVALUATION__ODOMETRY_SYNCHRONIZER_HPP_

#include "evaluation/odometry_buffer.hpp"
#include "evaluation/odometry_interpolator.hpp"
#include "evaluation/synchronized_sample.hpp"

class OdometrySynchronizer
{
public:

    explicit OdometrySynchronizer(
        double max_interpolation_gap = 0.1
    );

    bool getCommonTimeRange(
        const OdometryBuffer& ground_truth_buffer,
        const OdometryBuffer& odometry_buffer,
        const OdometryBuffer& localization_buffer,
        rclcpp::Time& oldest_timestamp,
        rclcpp::Time& latest_timestamp
    ) const;

    bool synchronize(
        const OdometryBuffer& ground_truth_buffer,
        const OdometryBuffer& odometry_buffer,
        const OdometryBuffer& localization_buffer,
        const rclcpp::Time& timestamp,
        SynchronizedSample& result
    ) const;

private:

    bool interpolateFromBuffer(
        const OdometryBuffer& buffer,
        const rclcpp::Time& timestamp,
        nav_msgs::msg::Odometry& result
    ) const;

    OdometryInterpolator interpolator_;
};

#endif