#include "localization/localization_node.hpp"

#include <cmath>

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

void LocalizationNode::publishLocalization()
{
  nav_msgs::msg::Odometry localization;

  // --------------------------------------------------
  // Header
  // --------------------------------------------------

  localization.header.stamp = this->get_clock()->now();
  localization.header.frame_id = "odom";
  localization.child_frame_id = "base_link";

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
  // Publication
  // --------------------------------------------------
  publishLocalization();
}