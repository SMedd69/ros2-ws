#include "imu/imu_node.hpp"

ImuNode::ImuNode()
  : Node("imu_node"),
    last_imu_received_(this->get_clock()->now()),
    imu_available_(false),
    message_count_(0)
{
  imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data",
    10,
    std::bind(&ImuNode::imuCallback, this, std::placeholders::_1)
  );

  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
    "/imu/processed",
    10
  );

  status_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&ImuNode::statusTimerCallback, this)
  );

  RCLCPP_INFO(this->get_logger(), "IMU node started");
}

void ImuNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  last_imu_received_ = this->get_clock()->now();

  message_count_++;

  if (!imu_available_)
  {
    imu_available_ = true;

    RCLCPP_INFO(this->get_logger(), "IMU source detected");
  }

  /*
   * Pour le moment, nous ne modifions pas les données.
   *
   * Cette étape deviendra plus tard l'endroit où nous
   * effectuerons calibration, compensation des biais,
   * filtrage, etc.
   */

  sensor_msgs::msg::Imu processed_msg = *msg;

  imu_publisher_->publish(processed_msg);
}

void ImuNode::statusTimerCallback()
{
  bool current_imu_available = false;

  if (imu_available_)
  {
    const rclcpp::Time now = this->get_clock()->now();

    const double elapsed = (now - last_imu_received_).seconds();

    current_imu_available = elapsed < 1.0;
  }

  if (current_imu_available != imu_available_)
  {
    imu_available_ = current_imu_available;

    if (imu_available_)
    {
      RCLCPP_INFO(this->get_logger(), "IMU source recovered");
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "IMU source lost");
    }
  }

  RCLCPP_INFO(this->get_logger(), "IMU: [%s] | Messages received: %lu",
    imu_available_ ? "OK" : "LOST",
    message_count_
  );
}