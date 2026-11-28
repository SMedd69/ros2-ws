#include "localization/localization_node.hpp"

#include <cmath>
#include <algorithm>
#include <stdexcept>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <rclcpp/create_timer.hpp>

LocalizationNode::LocalizationNode()
  : Node("localization_node"),
    last_odometry_received_(this->get_clock()->now()),
    last_imu_received_(this->get_clock()->now()),
    last_estimator_timestamp_(this->get_clock()->now()),
    estimator_initialized_(false),
    odometry_available_(false),
    imu_available_(false),
    new_odometry_available_(false),
    odometry_received_(false),
    imu_received_(false),
    new_imu_available_(false),
    position_variance_(0.01),
    orientation_variance_(0.05),
    velocity_variance_(0.02),
    angular_velocity_variance_(0.01)
{
  // --------------------------------------------------
  // Initialize estimator
  // --------------------------------------------------
  state_.setZero();

  initializeStateCovariance();
  initializeProcessNoise();
  initializeMeasurementModel();

  imu_max_measurement_age_ = this->declare_parameter<double>("imu_max_measurement_age", 0.1);
  imu_min_yaw_rate_variance_ = this->declare_parameter<double>("imu_min_yaw_rate_variance", 0.0025);

  if (
    !std::isfinite(imu_max_measurement_age_) ||
    !std::isfinite(imu_min_yaw_rate_variance_) ||
    imu_max_measurement_age_ <= 0.0 ||
    imu_min_yaw_rate_variance_ <= 0.0
  )
  {
    throw std::invalid_argument("Invalid IMU fusion parameters");
  }

  initializeImuMeasurementModel();

  // --------------------------------------------------
  // Odometry
  // --------------------------------------------------
  odometry_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom",
    10,
    std::bind(&LocalizationNode::odometryCallback, this, std::placeholders::_1)
  );

  // --------------------------------------------------
  // IMU
  // --------------------------------------------------
  imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/processed",
    10,
    std::bind(&LocalizationNode::imuCallback, this, std::placeholders::_1)
  );

  // --------------------------------------------------
  // Localization output
  // --------------------------------------------------
  localization_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
    "/localization/odometry",
    10
  );

  // --------------------------------------------------
  // Status
  // --------------------------------------------------
  status_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&LocalizationNode::statusTimerCallback, this)
  );

  // --------------------------------------------------
  // Estimator
  // --------------------------------------------------
  estimator_timer_ = rclcpp::create_timer(
    this,
    this->get_clock(),
    std::chrono::milliseconds(10),
    std::bind(&LocalizationNode::estimatorTimerCallback, this)
  );

  RCLCPP_INFO(this->get_logger(), "Localization node started");
}

// ======================================================
// ODOMETRY
// ======================================================
void LocalizationNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  last_odometry_received_ = this->get_clock()->now();

  latest_odometry_ = *msg;
  new_odometry_available_ = true;

  odometry_received_ = true;

  if (!odometry_available_)
  {
    odometry_available_ = true;
    RCLCPP_INFO(this->get_logger(), "Odometry source detected");
  }
}

// ======================================================
// IMU
// ======================================================
void LocalizationNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  last_imu_received_ = this->get_clock()->now();

  latest_imu_ = *msg;

  new_imu_available_ = true;

  imu_received_ = true;

  if (!imu_available_)
  {
    imu_available_ = true;

    RCLCPP_INFO(this->get_logger(), "IMU source detected");
  }
}

// ======================================================
// LOCALIZATION
// ======================================================
void LocalizationNode::initializeStateCovariance()
{
  state_covariance_.setZero();

  // Position
  state_covariance_(0, 0) = position_variance_;
  state_covariance_(1, 1) = position_variance_;
  state_covariance_(2, 2) = position_variance_;

  // Orientation
  state_covariance_(3, 3) = orientation_variance_;
  state_covariance_(4, 4) = orientation_variance_;
  state_covariance_(5, 5) = orientation_variance_;

  // Linear velocity
  state_covariance_(6, 6) = velocity_variance_;
  state_covariance_(7, 7) = velocity_variance_;
  state_covariance_(8, 8) = velocity_variance_;

  // Angular velocity
  state_covariance_(9, 9) = angular_velocity_variance_;
  state_covariance_(10, 10) = angular_velocity_variance_;
  state_covariance_(11, 11) = angular_velocity_variance_;
}

void LocalizationNode::initializeProcessNoise()
{
  process_noise_.setZero();

  // --------------------------------------------------
  // Position
  // --------------------------------------------------
  process_noise_(0, 0) = 0.001;
  process_noise_(1, 1) = 0.001;
  process_noise_(2, 2) = 0.001;

  // --------------------------------------------------
  // Orientation
  // --------------------------------------------------
  process_noise_(3, 3) = 0.001;
  process_noise_(4, 4) = 0.001;
  process_noise_(5, 5) = 0.002;

  // --------------------------------------------------
  // Linear velocity
  // --------------------------------------------------
  process_noise_(6, 6) = 0.01;
  process_noise_(7, 7) = 0.01;
  process_noise_(8, 8) = 0.01;

  // --------------------------------------------------
  // Angular velocity
  // --------------------------------------------------
  process_noise_(9, 9) = 0.01;
  process_noise_(10, 10) = 0.01;
  process_noise_(11, 11) = 0.02;
}

void LocalizationNode::initializeMeasurementModel()
{
  // --------------------------------------------------
  // Measurement model H
  // --------------------------------------------------

  measurement_matrix_.setIdentity();

  // --------------------------------------------------
  // Odometry measurement noise R
  // --------------------------------------------------

  measurement_noise_.setZero();

  // Position
  measurement_noise_(0, 0) = position_variance_;
  measurement_noise_(1, 1) = position_variance_;
  measurement_noise_(2, 2) = position_variance_;

  // Orientation
  measurement_noise_(3, 3) = orientation_variance_;
  measurement_noise_(4, 4) = orientation_variance_;
  measurement_noise_(5, 5) = orientation_variance_;

  // Linear velocity
  measurement_noise_(6, 6) = velocity_variance_;
  measurement_noise_(7, 7) = velocity_variance_;
  measurement_noise_(8, 8) = velocity_variance_;

  // Angular velocity
  measurement_noise_(9, 9) = angular_velocity_variance_;
  measurement_noise_(10, 10) = angular_velocity_variance_;
  measurement_noise_(11, 11) = angular_velocity_variance_;
}

void LocalizationNode::correctWithOdometry()
{
  // --------------------------------------------------
  // Build odometry measurement vector
  // --------------------------------------------------

  Eigen::Matrix<double, 12, 1> measurement;

  measurement(0) = latest_odometry_.pose.pose.position.x;
  measurement(1) = latest_odometry_.pose.pose.position.y;
  measurement(2) = latest_odometry_.pose.pose.position.z;

  // --------------------------------------------------
  // Odometry orientation
  // --------------------------------------------------

  tf2::Quaternion odom_quaternion(
    latest_odometry_.pose.pose.orientation.x,
    latest_odometry_.pose.pose.orientation.y,
    latest_odometry_.pose.pose.orientation.z,
    latest_odometry_.pose.pose.orientation.w
  );

  double odom_roll;
  double odom_pitch;
  double odom_yaw;

  tf2::Matrix3x3(odom_quaternion).getRPY(
    odom_roll,
    odom_pitch,
    odom_yaw
  );

  measurement(3) = odom_roll;
  measurement(4) = odom_pitch;
  measurement(5) = odom_yaw;

  // --------------------------------------------------
  // Linear velocity
  // --------------------------------------------------

  measurement(6) = latest_odometry_.twist.twist.linear.x;
  measurement(7) = latest_odometry_.twist.twist.linear.y;
  measurement(8) = latest_odometry_.twist.twist.linear.z;

  // --------------------------------------------------
  // Angular velocity
  // --------------------------------------------------

  measurement(9) = latest_odometry_.twist.twist.angular.x;
  measurement(10) = latest_odometry_.twist.twist.angular.y;
  measurement(11) = latest_odometry_.twist.twist.angular.z;

  // --------------------------------------------------
  // Innovation
  // --------------------------------------------------

  Eigen::Matrix<double, 12, 1> innovation;

  innovation = measurement - measurement_matrix_ * state_;

  // --------------------------------------------------
  // Normalize angular innovations
  // --------------------------------------------------

  innovation(3) = normalizeAngle(innovation(3));
  innovation(4) = normalizeAngle(innovation(4));
  innovation(5) = normalizeAngle(innovation(5));

  // --------------------------------------------------
  // Innovation covariance
  // --------------------------------------------------

  Eigen::Matrix<double, 12, 12> innovation_covariance;

  innovation_covariance =
    measurement_matrix_
    * state_covariance_
    * measurement_matrix_.transpose()
    + measurement_noise_;

  // --------------------------------------------------
  // Kalman gain
  // --------------------------------------------------

  Eigen::Matrix<double, 12, 12> kalman_gain;

  kalman_gain =
  state_covariance_
  * measurement_matrix_.transpose()
  * innovation_covariance.ldlt().solve(
      Eigen::Matrix<double, 12, 12>::Identity()
    );

  // --------------------------------------------------
  // State correction
  // --------------------------------------------------

  state_ += kalman_gain * innovation;

  // --------------------------------------------------
  // Normalize angles
  // --------------------------------------------------

  state_(3) = normalizeAngle(state_(3));
  state_(4) = normalizeAngle(state_(4));
  state_(5) = normalizeAngle(state_(5));

  // --------------------------------------------------
  // Covariance correction
  // --------------------------------------------------

  Eigen::Matrix<double, 12, 12> identity;

  identity.setIdentity();

  state_covariance_ =
    (identity - kalman_gain * measurement_matrix_)
    * state_covariance_;
}

void LocalizationNode::predictState(double dt)
{
  const double yaw = state_(YAW);

  const double vx = state_(VX);
  const double vy = state_(VY);
  const double vz = state_(VZ);

  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  // --------------------------------------------------
  // Position prediction
  // Local frame -> Odometry frame
  // --------------------------------------------------
  state_(X) += (cos_yaw * vx - sin_yaw * vy) * dt;
  state_(Y) += (sin_yaw * vx + cos_yaw * vy) * dt;
  state_(Z) += vz * dt;

  // --------------------------------------------------
  // Orientation prediction
  // --------------------------------------------------
  state_(ROLL) += state_(WX) * dt;
  state_(PITCH) += state_(WY) * dt;
  state_(YAW) += state_(WZ) * dt;

  // --------------------------------------------------
  // Normalize angles
  // --------------------------------------------------
  state_(ROLL) = normalizeAngle(state_(ROLL));
  state_(PITCH) = normalizeAngle(state_(PITCH));
  state_(YAW) = normalizeAngle(state_(YAW));
}

void LocalizationNode::predictCovariance(const StateMatrix& F)
{
  state_covariance_ = F * state_covariance_ * F.transpose() + process_noise_;
}

LocalizationNode::StateMatrix
LocalizationNode::computeStateJacobian(double dt) const
{
  StateMatrix F = StateMatrix::Identity();

  const double yaw = state_(YAW);

  const double vx = state_(VX);
  const double vy = state_(VY);

  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  // --------------------------------------------------
  // Position X derivatives
  // --------------------------------------------------
  F(X, YAW) = (-sin_yaw * vx - cos_yaw * vy) * dt;

  F(X, VX) = cos_yaw * dt;
  F(X, VY) = -sin_yaw * dt;

  // --------------------------------------------------
  // Position Y derivatives
  // --------------------------------------------------
  F(Y, YAW) = (cos_yaw * vx - sin_yaw * vy) * dt;

  F(Y, VX) = sin_yaw * dt;
  F(Y, VY) = cos_yaw * dt;

  // --------------------------------------------------
  // Position Z derivative
  // --------------------------------------------------
  F(Z, VZ) = dt;

  // --------------------------------------------------
  // Orientation derivatives
  // --------------------------------------------------
  F(ROLL, WX) = dt;
  F(PITCH, WY) = dt;
  F(YAW, WZ) = dt;

  return F;
}

void LocalizationNode::publishLocalization(const rclcpp::Time& timestamp)
{
  nav_msgs::msg::Odometry localization;

  // --------------------------------------------------
  // Header
  // --------------------------------------------------

  localization.header.stamp = timestamp;
  localization.header.frame_id = "odom";
  localization.child_frame_id = "base_root";

  // --------------------------------------------------
  // Position
  // --------------------------------------------------

  localization.pose.pose.position.x = state_(0);
  localization.pose.pose.position.y = state_(1);
  localization.pose.pose.position.z = state_(2);

  // --------------------------------------------------
  // Orientation
  // --------------------------------------------------

  tf2::Quaternion quaternion;

  quaternion.setRPY(
    state_(3),
    state_(4),
    state_(5)
  );

  localization.pose.pose.orientation.x = quaternion.x();
  localization.pose.pose.orientation.y = quaternion.y();
  localization.pose.pose.orientation.z = quaternion.z();
  localization.pose.pose.orientation.w = quaternion.w();

  // --------------------------------------------------
  // Linear velocity
  // --------------------------------------------------

  localization.twist.twist.linear.x = state_(6);
  localization.twist.twist.linear.y = state_(7);
  localization.twist.twist.linear.z = state_(8);

  // --------------------------------------------------
  // Angular velocity
  // --------------------------------------------------

  localization.twist.twist.angular.x = state_(9);
  localization.twist.twist.angular.y = state_(10);
  localization.twist.twist.angular.z = state_(11);

  // --------------------------------------------------
  // Pose covariance
  // --------------------------------------------------

  localization.pose.covariance.fill(0.0);

  localization.pose.covariance[0]  = state_covariance_(0, 0);
  localization.pose.covariance[7]  = state_covariance_(1, 1);
  localization.pose.covariance[14] = state_covariance_(2, 2);

  localization.pose.covariance[21] = state_covariance_(3, 3);
  localization.pose.covariance[28] = state_covariance_(4, 4);
  localization.pose.covariance[35] = state_covariance_(5, 5);

  // --------------------------------------------------
  // Twist covariance
  // --------------------------------------------------

  localization.twist.covariance.fill(0.0);

  localization.twist.covariance[0]  = state_covariance_(6, 6);
  localization.twist.covariance[7]  = state_covariance_(7, 7);
  localization.twist.covariance[14] = state_covariance_(8, 8);

  localization.twist.covariance[21] = state_covariance_(9, 9);
  localization.twist.covariance[28] = state_covariance_(10, 10);
  localization.twist.covariance[35] = state_covariance_(11, 11);

  // --------------------------------------------------
  // Publication
  // --------------------------------------------------

  localization_publisher_->publish(localization);
}

// ======================================================
// ANGLE UTILITIES
// ======================================================
double LocalizationNode::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// ======================================================
// STATUS
// ======================================================
void LocalizationNode::statusTimerCallback()
{
  const rclcpp::Time now = this->get_clock()->now();

  // --------------------------------------------------
  // Odometry availability
  // --------------------------------------------------
  bool current_odometry_available = false;

  if (odometry_available_)
  {
    const double elapsed = (now - last_odometry_received_).seconds();
    current_odometry_available = elapsed < 1.0;
  }

  if (current_odometry_available != odometry_available_)
  {
    odometry_available_ = current_odometry_available;

    if (odometry_available_)
      RCLCPP_INFO(this->get_logger(), "Odometry source recovered");
    else
      RCLCPP_WARN(this->get_logger(), "Odometry source lost");
  }

  // --------------------------------------------------
  // IMU availability
  // --------------------------------------------------
  bool current_imu_available = false;

  if (imu_available_)
  {
    const double elapsed = (now - last_imu_received_).seconds();

    current_imu_available = elapsed < 1.0;
  }

  if (current_imu_available != imu_available_)
  {
    imu_available_ = current_imu_available;

    if (imu_available_)
      RCLCPP_INFO(this->get_logger(), "IMU source recovered");
    else
      RCLCPP_WARN(this->get_logger(), "IMU source lost");
  }

  // --------------------------------------------------
  // Status
  // --------------------------------------------------
  RCLCPP_INFO(
    this->get_logger(),
    "Localization sources: "
    "Odometry [%s] | IMU [%s] | LiDAR [not available]",
    odometry_available_ ? "OK" : "LOST",
    imu_available_ ? "OK" : "LOST"
  );
}

// ======================================================
// ESTIMATOR
// ======================================================
void LocalizationNode::estimatorTimerCallback()
{
  const rclcpp::Time current_timestamp = this->get_clock()->now();

  // --------------------------------------------------
  // Wait for the first odometry measurement
  // --------------------------------------------------
  if (!odometry_received_)
  {
    return;
  }

  // --------------------------------------------------
  // Initialize estimator timing
  // --------------------------------------------------
  if (!estimator_initialized_)
  {
    last_estimator_timestamp_ = current_timestamp;
    estimator_initialized_ = true;

    RCLCPP_INFO(this->get_logger(), "Estimator timing initialized");

    return;
  }

  // --------------------------------------------------
  // Compute dt
  // --------------------------------------------------
  const double dt = (current_timestamp - last_estimator_timestamp_).seconds();

  last_estimator_timestamp_ = current_timestamp;

  // --------------------------------------------------
  // Validate dt
  // --------------------------------------------------
  if (dt <= 0.0 || dt > 0.1)
  {
    return;
  }

  // --------------------------------------------------
  // Prediction
  // --------------------------------------------------
  const StateMatrix F = computeStateJacobian(dt);

  predictState(dt);
  predictCovariance(F);

  // --------------------------------------------------
  // Odometry correction
  // --------------------------------------------------
  if (new_odometry_available_)
  {
    correctWithOdometry();
    new_odometry_available_ = false;
  }

  // --------------------------------------------------
  // IMU correction
  // --------------------------------------------------
  if (new_imu_available_)
  {
    correctWithImu();
    new_imu_available_ = false;
  }

  // --------------------------------------------------
  // Publication
  // --------------------------------------------------
  publishLocalization(current_timestamp);
}

void LocalizationNode::initializeImuMeasurementModel()
{
  imu_measurement_matrix_.setZero();

  imu_measurement_matrix_(0, WZ) = 1.0;
}

bool LocalizationNode::computeImuYawRate(const sensor_msgs::msg::Imu& imu, double& yaw_rate,double& variance) const
{
  // --------------------------------------------------
  // Measurement availability
  // --------------------------------------------------

  if (
    imu.orientation_covariance[0] == -1.0 ||
    imu.angular_velocity_covariance[0] == -1.0
  )
  {
    return false;
  }

  // Current robot configuration:
  // imu_link axes are aligned with base_link.

  if (imu.header.frame_id != "imu_link")
  {
    return false;
  }

  // --------------------------------------------------
  // Quaternion to Euler angles
  // --------------------------------------------------

  tf2::Quaternion q(
    imu.orientation.x,
    imu.orientation.y,
    imu.orientation.z,
    imu.orientation.w
  );

  const double norm_squared = q.length2();

  if (
    !std::isfinite(norm_squared) ||
    norm_squared < 1e-12
  )
  {
    return false;
  }

  q.normalize();

  double roll;
  double pitch;
  double yaw;

  tf2::Matrix3x3(q).getRPY(
    roll,
    pitch,
    yaw
  );

  const double cos_pitch = std::cos(pitch);

  // Avoid Euler angle singularities
  if (std::abs(cos_pitch) < 0.1)
  {
    return false;
  }

  // --------------------------------------------------
  // Compensated yaw rate
  // --------------------------------------------------

  const double sin_roll = std::sin(roll);
  const double cos_roll = std::cos(roll);

  yaw_rate =
    (
      imu.angular_velocity.y * sin_roll +
      imu.angular_velocity.z * cos_roll
    ) / cos_pitch;

  // --------------------------------------------------
  // Gyroscope covariance
  // --------------------------------------------------

  Eigen::Matrix3d gyro_covariance;

  for (int row = 0; row < 3; ++row)
  {
    for (int col = 0; col < 3; ++col)
    {
      gyro_covariance(row, col) =
        imu.angular_velocity_covariance[
          row * 3 + col
        ];
    }
  }

  if (!gyro_covariance.allFinite())
  {
    return false;
  }

  // --------------------------------------------------
  // Measurement Jacobian
  // --------------------------------------------------

  Eigen::RowVector3d J;

  J <<
    0.0,
    sin_roll / cos_pitch,
    cos_roll / cos_pitch;

  // --------------------------------------------------
  // Covariance propagation
  // --------------------------------------------------

  variance =
    (J * gyro_covariance * J.transpose())(0, 0);

  if (
    !std::isfinite(yaw_rate) ||
    !std::isfinite(variance) ||
    variance < 0.0
  )
  {
    return false;
  }

  variance = std::max(
    variance,
    imu_min_yaw_rate_variance_
  );

  return true;
}

void LocalizationNode::correctWithImu()
{
  // --------------------------------------------------
  // Measurement age
  // --------------------------------------------------

  const rclcpp::Time now =
    this->get_clock()->now();

  const rclcpp::Time measurement_timestamp(
    latest_imu_.header.stamp,
    now.get_clock_type()
  );

  const double age =
    (now - measurement_timestamp).seconds();

  if (
    age < 0.0 ||
    age > imu_max_measurement_age_
  )
  {
    return;
  }

  // --------------------------------------------------
  // Extract IMU measurement
  // --------------------------------------------------

  double yaw_rate;
  double variance;

  if (!computeImuYawRate(
    latest_imu_,
    yaw_rate,
    variance
  ))
  {
    return;
  }

  ImuMeasurementVector measurement;

  measurement(0) = yaw_rate;

  // --------------------------------------------------
  // Innovation
  // --------------------------------------------------

  const ImuMeasurementVector innovation =
    measurement -
    imu_measurement_matrix_ * state_;

  // --------------------------------------------------
  // Innovation covariance
  // --------------------------------------------------

  const double S =
    (
      imu_measurement_matrix_ *
      state_covariance_ *
      imu_measurement_matrix_.transpose()
    )(0, 0) + variance;

  if (!std::isfinite(S) || S <= 0.0)
  {
    return;
  }

  // --------------------------------------------------
  // Kalman gain
  // --------------------------------------------------

  const ImuKalmanGain K =
    (
      state_covariance_ *
      imu_measurement_matrix_.transpose()
    ) / S;

  // --------------------------------------------------
  // State correction
  // --------------------------------------------------

  state_ += K * innovation;

  state_(ROLL) = normalizeAngle(state_(ROLL));
  state_(PITCH) = normalizeAngle(state_(PITCH));
  state_(YAW) = normalizeAngle(state_(YAW));

  // --------------------------------------------------
  // Covariance correction — Joseph form
  // --------------------------------------------------

  const StateMatrix I =
    StateMatrix::Identity();

  const StateMatrix A =
    I - K * imu_measurement_matrix_;

  state_covariance_ =
    (
      A * state_covariance_ * A.transpose() +
      variance * K * K.transpose()
    ).eval();

  // Preserve numerical symmetry
  state_covariance_ =
    (
      0.5 *
      (
        state_covariance_ +
        state_covariance_.transpose()
      )
    ).eval();

  // --------------------------------------------------
  // Temporary debugging
  // --------------------------------------------------

  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    1000,
    "IMU fusion | Measured: %.6f | Estimated: %.6f | Innovation: %.6f | Gain WZ: %.4f",
    yaw_rate,
    state_(WZ),
    innovation(0),
    K(WZ, 0)
  );
}