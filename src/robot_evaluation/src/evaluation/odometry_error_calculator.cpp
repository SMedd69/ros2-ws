#include "evaluation/odometry_error_calculator.hpp"

#include <cmath>

double OdometryErrorCalculator::normalizeAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool OdometryErrorCalculator::validatePose(const Pose2D& pose)
{
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

bool OdometryErrorCalculator::validateSample(const AlignedSample& sample)
{
    if (sample.timestamp.get_clock_type()
        != RCL_ROS_TIME)
    {
        return false;
    }

    if (sample.timestamp.nanoseconds() < 0)
    {
        return false;
    }

    return validatePose(sample.ground_truth) && validatePose(sample.odometry) && validatePose(sample.localization);
}

bool OdometryErrorCalculator::validateError(const PoseError& error)
{
    return
        std::isfinite(error.x) && std::isfinite(error.y) &&
        std::isfinite(error.position) &&
        std::isfinite(error.longitudinal) && std::isfinite(error.lateral) &&
        std::isfinite(error.yaw) && std::isfinite(error.absolute_yaw) &&
        error.position >= 0.0 && error.absolute_yaw >= 0.0;
}

bool OdometryErrorCalculator::calculatePoseError(const Pose2D& ground_truth, const Pose2D& estimate, PoseError& result)
{
    PoseError error;

    // Cartesian errors
    error.x = estimate.x - ground_truth.x;
    error.y = estimate.y - ground_truth.y;

    // Euclidean position error
    error.position = std::hypot(error.x, error.y);

    // Ground truth orientation
    const double cos_yaw = std::cos(ground_truth.yaw);
    const double sin_yaw = std::sin(ground_truth.yaw);

    // Longitudinal error
    error.longitudinal = cos_yaw * error.x + sin_yaw * error.y;

    // Lateral error
    error.lateral = -sin_yaw * error.x + cos_yaw * error.y;

    // Signed orientation error
    error.yaw = normalizeAngle(normalizeAngle(estimate.yaw) - normalizeAngle(ground_truth.yaw));

    // Absolute orientation error
    error.absolute_yaw = std::abs(error.yaw);

    if (!validateError(error))
    {
        return false;
    }

    result = error;

    return true;
}

bool OdometryErrorCalculator::calculate(const AlignedSample& sample, EvaluationSample& result) const
{
    if (!validateSample(sample))
    {
        return false;
    }

    EvaluationSample evaluation;

    evaluation.aligned_sample = sample;

    // Odometry vs Ground Truth
    if (!calculatePoseError(sample.ground_truth, sample.odometry, evaluation.odometry_error))
    {
        return false;
    }

    // Localization vs Ground Truth
    if (!calculatePoseError(sample.ground_truth, sample.localization, evaluation.localization_error))
    {
        return false;
    }

    result = evaluation;

    return true;
}