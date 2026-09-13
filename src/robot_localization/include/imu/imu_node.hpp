#ifndef IMU_NODE_HPP
#define IMU_NODE_HPP

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

class ImuNode : public rclcpp::Node
{
public:
  ImuNode();

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  void statusTimerCallback();

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;

  rclcpp::TimerBase::SharedPtr status_timer_;

  rclcpp::Time last_imu_received_;

  bool imu_available_;

  uint64_t message_count_;
};

#endif // IMU_NODE_HPP