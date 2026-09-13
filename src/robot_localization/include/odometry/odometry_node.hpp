#ifndef ODOMETRY_NODE_HPP
#define ODOMETRY_NODE_HPP

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <robot_interfaces/msg/motion_estimate.hpp>

class OdometryNode: public rclcpp::Node
{
public:
  OdometryNode();

private:
  void motionEstimateCallback(const robot_interfaces::msg::MotionEstimate::SharedPtr motion);

  void publishOdometry(const rclcpp::Time& timestamp);
  void publishTransform(const rclcpp::Time& timestamp);

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Subscription<robot_interfaces::msg::MotionEstimate>::SharedPtr motion_estimate_subscriber_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  double x_;
  double y_;
  double z_;

  double roll_;
  double pitch_;
  double yaw_;

  double linear_velocity_x_;
  double linear_velocity_y_;
  double linear_velocity_z_;

  double angular_velocity_x_;
  double angular_velocity_y_;
  double angular_velocity_z_;
};

#endif // ODOMETRY_NODE_HPP