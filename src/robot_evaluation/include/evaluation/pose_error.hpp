#ifndef ROBOT_EVALUATION__POSE_ERROR_HPP_
#define ROBOT_EVALUATION__POSE_ERROR_HPP_

struct PoseError
{
    // Cartesian errors (meters)
    double x{0.0};
    double y{0.0};

    // Euclidean position error (meters)
    double position{0.0};

    // Errors expressed in the ground truth frame
    double longitudinal{0.0};
    double lateral{0.0};

    // Orientation errors (radians)
    double yaw{0.0};
    double absolute_yaw{0.0};
};

#endif