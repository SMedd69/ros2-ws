#ifndef ROBOT_EVALUATION__EVALUATION_SAMPLE_HPP_
#define ROBOT_EVALUATION__EVALUATION_SAMPLE_HPP_

#include "evaluation/aligned_sample.hpp"
#include "evaluation/pose_error.hpp"

struct EvaluationSample
{
    AlignedSample aligned_sample{};

    PoseError odometry_error{};

    PoseError localization_error{};
};

#endif