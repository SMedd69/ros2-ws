#ifndef IMU_NODE_HPP
#define IMU_NODE_HPP

#include <memory>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

class ImuNode : public rclcpp::Node
{
public:
  ImuNode();

private:
  // Callbacks
  void imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg
  );

  void statusTimerCallback();

  // Measurement processing
  bool validateMeasurement(
    const sensor_msgs::msg::Imu& msg
  ) const;

  void normalizeOrientation(
    sensor_msgs::msg::Imu& msg
  ) const;

  void compensateGyroscopeBias(
    sensor_msgs::msg::Imu& msg
  ) const;

  void configureCovariances(
    sensor_msgs::msg::Imu& msg
  ) const;

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr
    imu_subscriber_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr
    imu_publisher_;

  rclcpp::TimerBase::SharedPtr status_timer_;

  // Sensor status
  rclcpp::Time last_imu_received_;

  bool imu_available_;

  uint64_t message_count_;
  uint64_t rejected_message_count_;

  // Gyroscope calibration
  double gyro_bias_x_;
  double gyro_bias_y_;
  double gyro_bias_z_;

  // Default measurement variances
  double orientation_variance_;
  double angular_velocity_variance_;
  double linear_acceleration_variance_;
};

#endif // IMU_NODE_HPP