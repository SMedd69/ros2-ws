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
  enum StateIndex : int
  {
    X = 0,
    Y,
    Z,

    ROLL,
    PITCH,
    YAW,

    VX,
    VY,
    VZ,

    WX,
    WY,
    WZ,

    STATE_SIZE
  };

  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  void statusTimerCallback();

  double normalizeAngle(double angle);

  void initializeStateCovariance();
  void initializeProcessNoise();
  void initializeMeasurementModel();
  
  void correctWithOdometry();

  void predictState(double dt);

  void publishLocalization(const rclcpp::Time& timestamp);
  void estimatorTimerCallback();

  void initializeImuMeasurementModel();
  bool computeImuYawRate(const sensor_msgs::msg::Imu& imu, double& yaw_rate, double& variance) const;
  void correctWithImu();

  // Sources
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;

  // Output
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr localization_publisher_;

  // Status
  rclcpp::TimerBase::SharedPtr status_timer_;

  rclcpp::Time last_odometry_received_;
  rclcpp::Time last_imu_received_;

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

  bool new_imu_available_;

  double imu_max_measurement_age_;
  double imu_min_yaw_rate_variance_;

  // Fusion parameter
  double position_variance_;
  double orientation_variance_;
  double velocity_variance_;
  double angular_velocity_variance_;

  // --------------------------------------------------
  // State estimation
  // --------------------------------------------------
  using StateVector = Eigen::Matrix<double, STATE_SIZE, 1>;
  using StateMatrix = Eigen::Matrix<double, STATE_SIZE, STATE_SIZE>;

  using ImuMeasurementVector = Eigen::Matrix<double, 1, 1>;
  using ImuMeasurementMatrix = Eigen::Matrix<double, 1, STATE_SIZE>;
  using ImuKalmanGain = Eigen::Matrix<double, STATE_SIZE, 1>;

  ImuMeasurementMatrix imu_measurement_matrix_;
  
  void predictCovariance(const StateMatrix& F);
  StateMatrix computeStateJacobian(double dt) const;

  StateVector state_;

  StateMatrix state_covariance_;
  StateMatrix process_noise_;
  StateMatrix measurement_noise_;
  StateMatrix measurement_matrix_;
};

#endif // LOCALIZATION_NODE_HPP