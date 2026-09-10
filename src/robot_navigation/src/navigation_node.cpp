#include "navigation_node.hpp"

using namespace std::chrono_literals;

NavigationNode::NavigationNode()
  : Node("navigation_node")
{
  RCLCPP_INFO(this->get_logger(), "Navigation node started");

  goal_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/navigation/goal",
    10,
    std::bind(&NavigationNode::goal_callback, this, std::placeholders::_1)
  );

  timer_ = this->create_wall_timer(
    1s,
    std::bind(&NavigationNode::timer_callback, this)
  );
}

void NavigationNode::goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(),
    "New goal received: x=%.2f, y=%.2f",
    msg->pose.position.x,
    msg->pose.position.y
  );
}

void NavigationNode::timer_callback()
{
  // RCLCPP_INFO(this->get_logger(), "Navigation running...");
}