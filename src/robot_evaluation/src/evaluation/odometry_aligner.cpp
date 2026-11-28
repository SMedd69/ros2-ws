#include "evaluation/odometry_aligner.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>

#include <cmath>
#include <stdexcept>

OdometryAligner::OdometryAligner(
    double ground_truth_offset_x,
    double ground_truth_offset_y,
    double ground_truth_offset_z
)
    : ground_truth_offset_x_(ground_truth_offset_x),
      ground_truth_offset_y_(ground_truth_offset_y),
      ground_truth_offset_z_(ground_truth_offset_z)
{
    if (!std::isfinite(ground_truth_offset_x_) ||
        !std::isfinite(ground_truth_offset_y_) ||
        !std::isfinite(ground_truth_offset_z_))
    {
        throw std::invalid_argument(
            "Invalid ground truth offset"
        );
    }
}

double OdometryAligner::normalizeAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool OdometryAligner::validateSample(const SynchronizedSample& sample)
{
    if (sample.timestamp.get_clock_type() != RCL_ROS_TIME ||
        sample.timestamp.nanoseconds() < 0)
    {
        return false;
    }

    const auto validate_measurement = [&sample](const nav_msgs::msg::Odometry& msg)
    {
        if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U)
        {
            return false;
        }

        const rclcpp::Time timestamp(msg.header.stamp, RCL_ROS_TIME);

        return timestamp == sample.timestamp;
    };

    if (!validate_measurement(sample.ground_truth) ||
        !validate_measurement(sample.odometry) ||
        !validate_measurement(sample.localization))
    {
        return false;
    }

    return
        sample.ground_truth.header.frame_id == "world" &&
        sample.odometry.header.frame_id == "odom" &&
        sample.localization.header.frame_id == "odom" &&

        sample.ground_truth.child_frame_id == "base_root" &&
        sample.odometry.child_frame_id == "base_root" &&
        sample.localization.child_frame_id == "base_root";
}

bool OdometryAligner::extractPose(
    const nav_msgs::msg::Odometry& measurement,
    double offset_x, double offset_y, double offset_z,
    Pose2D& result
)
{
    const auto& position = measurement.pose.pose.position;
    const auto& orientation = measurement.pose.pose.orientation;

    if (!std::isfinite(position.x) ||
        !std::isfinite(position.y) ||
        !std::isfinite(position.z) ||
        !std::isfinite(orientation.x) ||
        !std::isfinite(orientation.y) ||
        !std::isfinite(orientation.z) ||
        !std::isfinite(orientation.w))
    {
        return false;
    }

    tf2::Quaternion quaternion(orientation.x, orientation.y, orientation.z, orientation.w);

    const double norm_squared = quaternion.length2();

    if (!std::isfinite(norm_squared) || norm_squared < 1e-12)
    {
        return false;
    }

    quaternion.normalize();

    const tf2::Matrix3x3 rotation(quaternion);

    double roll;
    double pitch;
    double yaw;

    rotation.getRPY(roll, pitch, yaw);

    if (!std::isfinite(yaw) || !std::isfinite(pitch) || std::abs(std::cos(pitch)) < 1e-6)
    {
        return false;
    }

    const tf2::Vector3 local_offset(offset_x, offset_y, offset_z);
    const tf2::Vector3 world_offset = rotation * local_offset;

    Pose2D pose;

    pose.x = position.x + world_offset.x();

    pose.y = position.y + world_offset.y();

    pose.yaw = normalizeAngle(yaw);

    if (!std::isfinite(pose.x) ||
        !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw))
    {
        return false;
    }

    result = pose;

    return true;
}

Pose2D OdometryAligner::computeRelativePose(const Pose2D& origin, const Pose2D& current)
{
    const double delta_x = current.x - origin.x;
    const double delta_y = current.y - origin.y;

    const double cos_yaw = std::cos(origin.yaw);
    const double sin_yaw = std::sin(origin.yaw);

    Pose2D relative;

    relative.x = cos_yaw * delta_x + sin_yaw * delta_y;
    relative.y = -sin_yaw * delta_x + cos_yaw * delta_y;

    relative.yaw = normalizeAngle(current.yaw - origin.yaw);

    return relative;
}

bool OdometryAligner::initialize(const SynchronizedSample& sample)
{
    if (initialized_ || !validateSample(sample))
    {
        return false;
    }

    Pose2D ground_truth;
    Pose2D odometry;
    Pose2D localization;

    if (!extractPose(sample.ground_truth, ground_truth_offset_x_, ground_truth_offset_y_, ground_truth_offset_z_, ground_truth))
    {
        return false;
    }

    if (!extractPose(sample.odometry, 0.0, 0.0, 0.0, odometry))
    {
        return false;
    }

    if (!extractPose(sample.localization, 0.0, 0.0, 0.0, localization))
    {
        return false;
    }

    ground_truth_origin_ = ground_truth;

    odometry_origin_ = odometry;

    localization_origin_ = localization;

    origin_timestamp_ = sample.timestamp;

    initialized_ = true;

    return true;
}

bool OdometryAligner::align(const SynchronizedSample& sample, AlignedSample& result) const
{
    if (!initialized_ || !validateSample(sample))
    {
        return false;
    }

    if (sample.timestamp < origin_timestamp_)
    {
        return false;
    }

    Pose2D ground_truth;
    Pose2D odometry;
    Pose2D localization;

    if (!extractPose(
            sample.ground_truth,
            ground_truth_offset_x_,
            ground_truth_offset_y_,
            ground_truth_offset_z_,
            ground_truth))
    {
        return false;
    }

    if (!extractPose(
            sample.odometry,
            0.0,
            0.0,
            0.0,
            odometry))
    {
        return false;
    }

    if (!extractPose(
            sample.localization,
            0.0,
            0.0,
            0.0,
            localization))
    {
        return false;
    }

    AlignedSample aligned;

    aligned.timestamp = sample.timestamp;

    aligned.ground_truth = computeRelativePose(ground_truth_origin_, ground_truth);

    aligned.odometry = computeRelativePose(odometry_origin_, odometry);

    aligned.localization = computeRelativePose(localization_origin_, localization);

    const auto valid_pose = [](const Pose2D& pose)
    {
        return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
    };

    if (!valid_pose(aligned.ground_truth) ||
        !valid_pose(aligned.odometry) ||
        !valid_pose(aligned.localization))
    {
        return false;
    }

    result = aligned;

    return true;
}

bool OdometryAligner::isInitialized() const
{
    return initialized_;
}

void OdometryAligner::reset()
{
    ground_truth_origin_ = Pose2D{};

    odometry_origin_ = Pose2D{};

    localization_origin_ = Pose2D{};

    origin_timestamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

    initialized_ = false;
}