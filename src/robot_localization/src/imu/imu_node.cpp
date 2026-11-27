#include "imu/imu_node.hpp"

#include <cmath>
#include <algorithm>
#include <stdexcept>

ImuNode::ImuNode()
  : Node("imu_node"),
    last_imu_received_(this->get_clock()->now()),
    imu_available_(false),
    message_count_(0),
    rejected_message_count_(0)
{
  // --------------------------------------------------
  // Gyroscope calibration parameters
  // --------------------------------------------------
  gyro_bias_x_ = this->declare_parameter<double>("gyro_bias_x", 0.0);
  gyro_bias_y_ = this->declare_parameter<double>("gyro_bias_y", 0.0);
  gyro_bias_z_ = this->declare_parameter<double>("gyro_bias_z", 0.0);

  // --------------------------------------------------
  // Measurement uncertainty parameters
  // --------------------------------------------------
  orientation_variance_ = this->declare_parameter<double>("orientation_variance", 0.0025);
  angular_velocity_variance_ = this->declare_parameter<double>("angular_velocity_variance", 0.0025);
  linear_acceleration_variance_ = this->declare_parameter<double>("linear_acceleration_variance", 0.04);

  if (
    !std::isfinite(gyro_bias_x_) ||
    !std::isfinite(gyro_bias_y_) ||
    !std::isfinite(gyro_bias_z_) ||
    !std::isfinite(orientation_variance_) ||
    !std::isfinite(angular_velocity_variance_) ||
    !std::isfinite(linear_acceleration_variance_) ||
    orientation_variance_ <= 0.0 ||
    angular_velocity_variance_ <= 0.0 ||
    linear_acceleration_variance_ <= 0.0
  )
  {
    throw std::invalid_argument("Invalid IMU parameters");
  }

  // --------------------------------------------------
  // ROS interfaces
  // --------------------------------------------------

  imu_subscriber_ =
    this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data",
      10,
      std::bind(
        &ImuNode::imuCallback,
        this,
        std::placeholders::_1
      )
    );

  imu_publisher_ =
    this->create_publisher<sensor_msgs::msg::Imu>(
      "/imu/processed",
      10
    );

  status_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(
      &ImuNode::statusTimerCallback,
      this
    )
  );

  RCLCPP_INFO(this->get_logger(), "IMU node started");
}

void ImuNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  message_count_++;

  // --------------------------------------------------
  // Measurement validation
  // --------------------------------------------------
  if (!validateMeasurement(*msg))
  {
    rejected_message_count_++;

    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "Invalid IMU measurement rejected"
    );

    return;
  }

  // --------------------------------------------------
  // Measurement processing
  // --------------------------------------------------
  sensor_msgs::msg::Imu processed_msg = *msg;

  normalizeOrientation(processed_msg);

  compensateGyroscopeBias(processed_msg);

  configureCovariances(processed_msg);

  // --------------------------------------------------
  // Validate processed measurement
  // --------------------------------------------------
  if (!validateMeasurement(processed_msg))
  {
    rejected_message_count_++;
    return;
  }

  // --------------------------------------------------
  // Sensor availability
  // --------------------------------------------------
  last_imu_received_ = this->get_clock()->now();

  if (!imu_available_)
  {
    imu_available_ = true;

    RCLCPP_INFO(this->get_logger(), "IMU source available");
  }

  // --------------------------------------------------
  // Publication
  // --------------------------------------------------
  imu_publisher_->publish(processed_msg);
}

void ImuNode::statusTimerCallback()
{
  if (imu_available_)
  {
    const rclcpp::Time now = this->get_clock()->now();

    const double elapsed =
      (now - last_imu_received_).seconds();

    if (elapsed < 0.0 || elapsed >= 1.0)
    {
      imu_available_ = false;

      RCLCPP_WARN(
        this->get_logger(),
        "IMU source lost or clock reset"
      );
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "IMU: [%s] | Received: %llu | Rejected: %llu",
    imu_available_ ? "OK" : "LOST",
    static_cast<unsigned long long>(message_count_),
    static_cast<unsigned long long>(rejected_message_count_)
  );
}

bool ImuNode::validateMeasurement(
  const sensor_msgs::msg::Imu& msg
) const
{
  // Angular velocity
  const auto& angular = msg.angular_velocity;

  if (
    !std::isfinite(angular.x) ||
    !std::isfinite(angular.y) ||
    !std::isfinite(angular.z)
  )
  {
    return false;
  }

  // Linear acceleration
  const auto& acceleration = msg.linear_acceleration;

  if (
    !std::isfinite(acceleration.x) ||
    !std::isfinite(acceleration.y) ||
    !std::isfinite(acceleration.z)
  )
  {
    return false;
  }

  // Orientation, if available
  if (msg.orientation_covariance[0] != -1.0)
  {
    const auto& q = msg.orientation;

    if (
      !std::isfinite(q.x) ||
      !std::isfinite(q.y) ||
      !std::isfinite(q.z) ||
      !std::isfinite(q.w)
    )
    {
      return false;
    }

    const double norm = std::hypot(
      std::hypot(q.x, q.y),
      std::hypot(q.z, q.w)
    );

    if (!std::isfinite(norm) || norm < 1e-6)
    {
      return false;
    }
  }

  // Covariance validation
  const auto valid_covariance = [](const auto& covariance)
  {
    if (covariance[0] == -1.0)
    {
      return true;
    }

    return std::all_of(
      covariance.begin(),
      covariance.end(),
      [](double value)
      {
        return std::isfinite(value);
      }
    ) &&
    covariance[0] >= 0.0 &&
    covariance[4] >= 0.0 &&
    covariance[8] >= 0.0;
  };

  return
    valid_covariance(msg.orientation_covariance) &&
    valid_covariance(msg.angular_velocity_covariance) &&
    valid_covariance(msg.linear_acceleration_covariance);
}

void ImuNode::normalizeOrientation(sensor_msgs::msg::Imu& msg) const
{
  if (msg.orientation_covariance[0] == -1.0)
  {
    return;
  }

  auto& q = msg.orientation;

  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));

  q.x /= norm;
  q.y /= norm;
  q.z /= norm;
  q.w /= norm;
}

void ImuNode::compensateGyroscopeBias(sensor_msgs::msg::Imu& msg) const
{
  if (msg.angular_velocity_covariance[0] == -1.0)
  {
    return;
  }

  msg.angular_velocity.x -= gyro_bias_x_;
  msg.angular_velocity.y -= gyro_bias_y_;
  msg.angular_velocity.z -= gyro_bias_z_;
}

void ImuNode::configureCovariances(sensor_msgs::msg::Imu& msg) const
{
  const auto configure = [](auto& covariance, double variance)
  {
    // Measurement unavailable
    if (covariance[0] == -1.0)
    {
      return;
    }

    const bool unknown = std::all_of(
      covariance.begin(),
      covariance.end(),
      [](double value)
      {
        return value == 0.0;
      }
    );

    // Preserve known covariance
    if (!unknown)
    {
      return;
    }

    covariance.fill(0.0);

    covariance[0] = variance;
    covariance[4] = variance;
    covariance[8] = variance;
  };

  configure(msg.orientation_covariance, orientation_variance_);
  configure(msg.angular_velocity_covariance, angular_velocity_variance_);
  configure(msg.linear_acceleration_covariance, linear_acceleration_variance_);
}