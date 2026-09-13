#ifndef DIFFERENTIAL_DRIVE_NODE_HPP
#define DIFFERENTIAL_DRIVE_NODE_HPP

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joint_state.hpp>
#include <robot_interfaces/msg/motion_estimate.hpp>

#include <builtin_interfaces/msg/time.hpp>

class DifferentialDriveNode : public rclcpp::Node
{
public:
  DifferentialDriveNode();

private:
  // ============================================================
  // Callback
  // ============================================================
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // ============================================================
  // Calcul du mouvement
  // ============================================================
  void publishMotionEstimate(double delta_left, double delta_right, double delta_time, const builtin_interfaces::msg::Time& stamp);

  // ============================================================
  // Configuration
  // ============================================================
  std::string left_joint_name_;
  std::string right_joint_name_;

  double wheel_radius_;
  double wheel_separation_;

  // ============================================================
  // État précédent
  // ============================================================
  double previous_left_position_;
  double previous_right_position_;

  rclcpp::Time previous_time_;

  bool initialized_;

  // ============================================================
  // ROS
  // ============================================================
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscriber_;
  rclcpp::Publisher<robot_interfaces::msg::MotionEstimate>::SharedPtr motion_estimate_publisher_;
};


#endif // DIFFERENTIAL_DRIVE_NODE_HPP