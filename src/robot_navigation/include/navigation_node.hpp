#ifndef ROBOT_NAVIGATION__NAVIGATION_NODE_HPP_
#define ROBOT_NAVIGATION__NAVIGATION_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

class NavigationNode : public rclcpp::Node
{
public:
  NavigationNode();

private:
  void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void timer_callback();

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif