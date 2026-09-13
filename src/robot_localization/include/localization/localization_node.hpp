#ifndef LOCALIZATION_NODE_HPP
#define LOCALIZATION_NODE_HPP

#include <memory>
#include <array>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2/LinearMath/Quaternion.h>

#include <Eigen/Dense>

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode();

private:

  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  void statusTimerCallback();

  double normalizeAngle(double angle);

  void initializeStateCovariance();
  void initializeProcessNoise();
  void initializeMeasurementModel();
  
  void correctWithOdometry();

  void predictState(double dt);
  void predictCovariance(double dt);

  void publishLocalization();
  void estimatorTimerCallback();

  // Sources
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;

  // Output
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr localization_publisher_;

  // Status
  rclcpp::TimerBase::SharedPtr status_timer_;

  rclcpp::Time last_odometry_received_;
  rclcpp::Time last_imu_received_;

  rclcpp::Time last_odom_timestamp_;

  rclcpp::TimerBase::SharedPtr estimator_timer_;
  rclcpp::Time last_estimator_timestamp_;
  bool estimator_initialized_;

  bool odometry_available_;
  bool imu_available_;

  bool new_odometry_available_;

  // Latest sensor data
  nav_msgs::msg::Odometry latest_odometry_;
  sensor_msgs::msg::Imu latest_imu_;

  bool odometry_received_;
  bool imu_received_;

  // Estimated state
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

  // Fusion parameter
  double position_variance_;
  double orientation_variance_;
  double velocity_variance_;
  double angular_velocity_variance_;

  // --------------------------------------------------
  // State estimation
  // --------------------------------------------------
  Eigen::Matrix<double, 12, 1> state_;
  Eigen::Matrix<double, 12, 12> state_covariance_;
  Eigen::Matrix<double, 12, 12> process_noise_;
  Eigen::Matrix<double, 12, 12> measurement_noise_;
  Eigen::Matrix<double, 12, 12> measurement_matrix_;
};

#endif // LOCALIZATION_NODE_HPP