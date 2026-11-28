#ifndef ROBOT_EVALUATION__ODOMETRY_ALIGNER_HPP_
#define ROBOT_EVALUATION__ODOMETRY_ALIGNER_HPP_

#include <nav_msgs/msg/odometry.hpp>

#include "evaluation/pose_2d.hpp"
#include "evaluation/synchronized_sample.hpp"
#include "evaluation/aligned_sample.hpp"

class OdometryAligner
{
public:

    explicit OdometryAligner(
        double ground_truth_offset_x = -0.08,
        double ground_truth_offset_y = 0.0,
        double ground_truth_offset_z = 0.0
    );

    bool initialize(
        const SynchronizedSample& sample
    );

    bool align(
        const SynchronizedSample& sample,
        AlignedSample& result
    ) const;

    bool isInitialized() const;

    void reset();

private:

    static double normalizeAngle(
        double angle
    );

    static bool validateSample(
        const SynchronizedSample& sample
    );

    static bool extractPose(
        const nav_msgs::msg::Odometry& measurement,
        double offset_x,
        double offset_y,
        double offset_z,
        Pose2D& result
    );

    static Pose2D computeRelativePose(
        const Pose2D& origin,
        const Pose2D& current
    );

    Pose2D ground_truth_origin_;

    Pose2D odometry_origin_;

    Pose2D localization_origin_;

    rclcpp::Time origin_timestamp_{
        0, 0, RCL_ROS_TIME
    };

    double ground_truth_offset_x_;

    double ground_truth_offset_y_;

    double ground_truth_offset_z_;

    bool initialized_{false};
};

#endif