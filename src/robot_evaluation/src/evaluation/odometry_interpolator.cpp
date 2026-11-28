#include "evaluation/odometry_interpolator.hpp"

#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <algorithm>
#include <stdexcept>

OdometryInterpolator::OdometryInterpolator(
    double max_interpolation_gap)
    : max_interpolation_gap_(max_interpolation_gap)
{
    if (!std::isfinite(max_interpolation_gap_) ||
        max_interpolation_gap_ <= 0.0)
    {
        throw std::invalid_argument(
            "Invalid maximum interpolation gap"
        );
    }
}

double OdometryInterpolator::lerp(
    double start,
    double end,
    double alpha)
{
    return (1.0 - alpha) * start + alpha * end;
}

bool OdometryInterpolator::validateMeasurement(
    const nav_msgs::msg::Odometry& measurement)
{
    const auto& stamp = measurement.header.stamp;

    if (stamp.sec < 0 ||
        stamp.nanosec >= 1000000000U)
    {
        return false;
    }

    if (measurement.header.frame_id.empty() ||
        measurement.child_frame_id.empty())
    {
        return false;
    }

    const auto& p = measurement.pose.pose.position;
    const auto& q = measurement.pose.pose.orientation;

    const auto& v = measurement.twist.twist.linear;
    const auto& w = measurement.twist.twist.angular;

    if (!std::isfinite(p.x) ||
        !std::isfinite(p.y) ||
        !std::isfinite(p.z) ||
        !std::isfinite(q.x) ||
        !std::isfinite(q.y) ||
        !std::isfinite(q.z) ||
        !std::isfinite(q.w) ||
        !std::isfinite(v.x) ||
        !std::isfinite(v.y) ||
        !std::isfinite(v.z) ||
        !std::isfinite(w.x) ||
        !std::isfinite(w.y) ||
        !std::isfinite(w.z))
    {
        return false;
    }

    const double norm_squared =
        q.x * q.x +
        q.y * q.y +
        q.z * q.z +
        q.w * q.w;

    if (!std::isfinite(norm_squared) ||
        norm_squared < 1e-12)
    {
        return false;
    }

    const auto is_finite = [](double value)
    {
        return std::isfinite(value);
    };

    return std::all_of(
        measurement.pose.covariance.begin(),
        measurement.pose.covariance.end(),
        is_finite
    ) &&
    std::all_of(
        measurement.twist.covariance.begin(),
        measurement.twist.covariance.end(),
        is_finite
    );
}

bool OdometryInterpolator::interpolateOrientation(
    const geometry_msgs::msg::Quaternion& before,
    const geometry_msgs::msg::Quaternion& after,
    double alpha,
    geometry_msgs::msg::Quaternion& result)
{
    tf2::Quaternion q0(
        before.x,
        before.y,
        before.z,
        before.w
    );

    tf2::Quaternion q1(
        after.x,
        after.y,
        after.z,
        after.w
    );

    q0.normalize();
    q1.normalize();

    // Sélection du chemin de rotation le plus court.
    if (q0.dot(q1) < 0.0)
    {
        q1 = tf2::Quaternion(
            -q1.x(),
            -q1.y(),
            -q1.z(),
            -q1.w()
        );
    }

    tf2::Quaternion interpolated =
        q0.slerp(q1, alpha);

    const double norm_squared =
        interpolated.length2();

    if (!std::isfinite(norm_squared) ||
        norm_squared < 1e-12)
    {
        return false;
    }

    interpolated.normalize();

    result.x = interpolated.x();
    result.y = interpolated.y();
    result.z = interpolated.z();
    result.w = interpolated.w();

    return true;
}

bool OdometryInterpolator::interpolate(
    const nav_msgs::msg::Odometry& before,
    const nav_msgs::msg::Odometry& after,
    const rclcpp::Time& timestamp,
    nav_msgs::msg::Odometry& result) const
{
    if (timestamp.get_clock_type() != RCL_ROS_TIME)
    {
        return false;
    }

    if (!validateMeasurement(before) || !validateMeasurement(after))
    {
        return false;
    }

    if (before.header.frame_id != after.header.frame_id ||
        before.child_frame_id != after.child_frame_id)
    {
        return false;
    }

    const rclcpp::Time t0(before.header.stamp, RCL_ROS_TIME);
    const rclcpp::Time t1(after.header.stamp, RCL_ROS_TIME);

    if (t1 < t0)
    {
        return false;
    }

    if (timestamp < t0 || timestamp > t1)
    {
        return false;
    }

    // Correspondance exacte : aucune interpolation.
    if (timestamp == t0 || timestamp == t1)
    {
        result = timestamp == t0 ? before : after;

        return true;
    }

    const double duration = (t1 - t0).seconds();

    if (duration <= 0.0 || duration > max_interpolation_gap_)
    {
        return false;
    }

    const double alpha = (timestamp - t0).seconds() / duration;

    nav_msgs::msg::Odometry interpolated;

    interpolated.header.stamp = timestamp;

    interpolated.header.frame_id = before.header.frame_id;
    interpolated.child_frame_id = before.child_frame_id;

    const auto& p0 = before.pose.pose.position;
    const auto& p1 = after.pose.pose.position;

    auto& p = interpolated.pose.pose.position;

    p.x = lerp(p0.x, p1.x, alpha);
    p.y = lerp(p0.y, p1.y, alpha);
    p.z = lerp(p0.z, p1.z, alpha);

    if (!interpolateOrientation(
    before.pose.pose.orientation,
    after.pose.pose.orientation,
    alpha,
    interpolated.pose.pose.orientation))
    {
        return false;
    }

    const auto& v0 = before.twist.twist.linear;
    const auto& v1 = after.twist.twist.linear;

    auto& v = interpolated.twist.twist.linear;

    v.x = lerp(v0.x, v1.x, alpha);
    v.y = lerp(v0.y, v1.y, alpha);
    v.z = lerp(v0.z, v1.z, alpha);

    const auto& w0 = before.twist.twist.angular;
    const auto& w1 = after.twist.twist.angular;

    auto& w = interpolated.twist.twist.angular;

    w.x = lerp(w0.x, w1.x, alpha);
    w.y = lerp(w0.y, w1.y, alpha);
    w.z = lerp(w0.z, w1.z, alpha);

    for (std::size_t i = 0; i < interpolated.pose.covariance.size(); ++i)
    {
        interpolated.pose.covariance[i] = lerp(
            before.pose.covariance[i],
            after.pose.covariance[i],
            alpha
        );

        interpolated.twist.covariance[i] = lerp(
            before.twist.covariance[i],
            after.twist.covariance[i],
            alpha
        );
    }

    if (!validateMeasurement(interpolated))
    {
        return false;
    }

    result = interpolated;

    return true;
}