#include "odometry/odometry_node.hpp"

#include <cmath>
#include <tf2/LinearMath/Quaternion.h>

OdometryNode::OdometryNode()
    : Node("odometry_node"),
      x_(0.0), y_(0.0), z_(0.0),
      roll_(0.0), pitch_(0.0), yaw_(0.0),
      linear_velocity_x_(0.0), linear_velocity_y_(0.0), linear_velocity_z_(0.0),
      angular_velocity_x_(0.0), angular_velocity_y_(0.0), angular_velocity_z_(0.0)
{
  odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

  motion_estimate_subscriber_ = this->create_subscription<robot_interfaces::msg::MotionEstimate>(
    "/robot/motion_estimate",
    10,
    std::bind(&OdometryNode::motionEstimateCallback, this, std::placeholders::_1)
  );

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(this->get_logger(), "Odometry node started");
}

void OdometryNode::motionEstimateCallback(const robot_interfaces::msg::MotionEstimate::SharedPtr motion)
{
  // Mise a jour position
  const double cos_yaw = std::cos(yaw_);
  const double sin_yaw = std::sin(yaw_);

  x_ += cos_yaw * motion->delta_x - sin_yaw * motion->delta_y;
  y_ += sin_yaw * motion->delta_x + cos_yaw * motion->delta_y;
  z_ += motion->delta_z;

  // Mise à jour orientation
  roll_ += motion->delta_roll;
  pitch_ += motion->delta_pitch;
  yaw_ += motion->delta_yaw;

  // Normalisation des angles
  roll_ = std::atan2(std::sin(roll_), std::cos(roll_));
  pitch_ = std::atan2(std::sin(pitch_), std::cos(pitch_));
  yaw_ = std::atan2(std::sin(yaw_), std::cos(yaw_));

  // Mise à jour vitesses
  linear_velocity_x_ = motion->linear_velocity_x;
  linear_velocity_y_ = motion->linear_velocity_y;
  linear_velocity_z_ = motion->linear_velocity_z;

  angular_velocity_x_ = motion->angular_velocity_x;
  angular_velocity_y_ = motion->angular_velocity_y;
  angular_velocity_z_ = motion->angular_velocity_z;

  const auto timestamp = motion->stamp;

  // Publication
  publishOdometry(timestamp);
  publishTransform(timestamp);
}

void OdometryNode::publishOdometry(const rclcpp::Time& timestamp)
{
  nav_msgs::msg::Odometry odometry;

  odometry.header.stamp = timestamp;
  odometry.header.frame_id = "odom";

  odometry.child_frame_id = "base_root";

  // Postition
  odometry.pose.pose.position.x = x_;
  odometry.pose.pose.position.y = y_;
  odometry.pose.pose.position.z = z_;

  // Orientation
  tf2::Quaternion quaternion;

  quaternion.setRPY(roll_, pitch_, yaw_);

  odometry.pose.pose.orientation.x = quaternion.x();
  odometry.pose.pose.orientation.y = quaternion.y();
  odometry.pose.pose.orientation.z = quaternion.z();
  odometry.pose.pose.orientation.w = quaternion.w();

  // Vitesse
  odometry.twist.twist.linear.x = linear_velocity_x_;
  odometry.twist.twist.linear.y = linear_velocity_y_;
  odometry.twist.twist.linear.z = linear_velocity_z_;

  odometry.twist.twist.angular.x = angular_velocity_x_;
  odometry.twist.twist.angular.y = angular_velocity_y_;
  odometry.twist.twist.angular.z = angular_velocity_z_;

  // Publication
  odometry_publisher_->publish(odometry);
}

void OdometryNode::publishTransform(const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform;

  transform.header.stamp = timestamp;

  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_root";

  // Position
  transform.transform.translation.x = x_;
  transform.transform.translation.y = y_;
  transform.transform.translation.z = z_;

  // Orientation
  tf2::Quaternion quaternion;

  quaternion.setRPY(roll_, pitch_, yaw_);

  transform.transform.rotation.x = quaternion.x();
  transform.transform.rotation.y = quaternion.y();
  transform.transform.rotation.z = quaternion.z();
  transform.transform.rotation.w = quaternion.w();

  tf_broadcaster_->sendTransform(transform);
}