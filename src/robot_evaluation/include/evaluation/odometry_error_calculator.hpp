#ifndef ROBOT_EVALUATION__ODOMETRY_ERROR_CALCULATOR_HPP_
#define ROBOT_EVALUATION__ODOMETRY_ERROR_CALCULATOR_HPP_

#include "evaluation/aligned_sample.hpp"
#include "evaluation/pose_error.hpp"
#include "evaluation/evaluation_sample.hpp"

class OdometryErrorCalculator
{
public:

    OdometryErrorCalculator() = default;

    bool calculate(
        const AlignedSample& sample,
        EvaluationSample& result
    ) const;

private:

    static double normalizeAngle(
        double angle
    );

    static bool validatePose(
        const Pose2D& pose
    );

    static bool validateSample(
        const AlignedSample& sample
    );

    static bool validateError(
        const PoseError& error
    );

    static bool calculatePoseError(
        const Pose2D& ground_truth,
        const Pose2D& estimate,
        PoseError& result
    );
};

#endif