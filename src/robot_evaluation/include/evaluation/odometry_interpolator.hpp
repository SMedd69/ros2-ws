#ifndef ROBOT_EVALUATION__ODOMETRY_INTERPOLATOR_HPP_
#define ROBOT_EVALUATION__ODOMETRY_INTERPOLATOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <geometry_msgs/msg/quaternion.hpp>

class OdometryInterpolator
{
public:

    explicit OdometryInterpolator(
        double max_interpolation_gap = 0.1
    );

    bool interpolate(
        const nav_msgs::msg::Odometry& before,
        const nav_msgs::msg::Odometry& after,
        const rclcpp::Time& timestamp,
        nav_msgs::msg::Odometry& result
    ) const;

private:

    static double lerp(
        double start,
        double end,
        double alpha
    );

    static bool interpolateOrientation(
        const geometry_msgs::msg::Quaternion& before,
        const geometry_msgs::msg::Quaternion& after,
        double alpha,
        geometry_msgs::msg::Quaternion& result
    );

    static bool validateMeasurement(
        const nav_msgs::msg::Odometry& measurement
    );

    double max_interpolation_gap_;
};

#endif