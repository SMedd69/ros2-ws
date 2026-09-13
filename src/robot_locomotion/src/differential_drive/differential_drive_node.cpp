#include "differential_drive/differential_drive_node.hpp"

#include <cmath>
#include <algorithm>

#define WHEEL_RADIUS 0.15
#define WHEEL_SEPARATION 0.36

DifferentialDriveNode::DifferentialDriveNode()
  : Node("differential_drive_node"),
    left_joint_name_("left_wheel_joint"), right_joint_name_("right_wheel_joint"),
    wheel_radius_(WHEEL_RADIUS), wheel_separation_(WHEEL_SEPARATION),
    previous_left_position_(0.0), previous_right_position_(0.0),
    previous_time_(this->get_clock()->now()),
    initialized_(false)
{
  // Publisher
  motion_estimate_publisher_ = this->create_publisher<robot_interfaces::msg::MotionEstimate>(
    "/robot/motion_estimate",
    10
  );

  // Subscriber
  joint_state_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states",
    10,
    std::bind(
      &DifferentialDriveNode::jointStateCallback,
      this,
      std::placeholders::_1
    )
  );

  // Informations
  RCLCPP_INFO(this->get_logger(), "Differential drive node started");

  RCLCPP_INFO(this->get_logger(), "Wheel radius: %.3f m", wheel_radius_);
  RCLCPP_INFO(this->get_logger(), "Wheel separation: %.3f m", wheel_separation_);
}

// Joint State Callback
void DifferentialDriveNode::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // Recherche des deux roues
  auto left_it = std::find(msg->name.begin(), msg->name.end(), left_joint_name_);
  auto right_it = std::find(msg->name.begin(), msg->name.end(), right_joint_name_);

  // Vérification
  if (left_it == msg->name.end() || right_it == msg->name.end())
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      5000,
      "Wheel joints not found in /joint_states"
    );
    return;
  }

  // Récupération des indices
  const std::size_t left_index = std::distance(msg->name.begin(), left_it);
  const std::size_t right_index = std::distance(msg->name.begin(), right_it);

  // Vérification des positions
  if (left_index >= msg->position.size() || right_index >= msg->position.size())
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      5000,
      "Invalid wheel position data"
    );

    return;
  }

  const double left_position = msg->position[left_index];
  const double right_position = msg->position[right_index];

  // Première mesure
  if (!initialized_)
  {
    previous_left_position_ = left_position;
    previous_right_position_ = right_position;

    previous_time_ = msg->header.stamp;

    initialized_ = true;

    return;
  }

  // Variation des roues
  const double delta_left = left_position - previous_left_position_;
  const double delta_right = right_position - previous_right_position_;

  // Temps écoulé
  const rclcpp::Time current_time = msg->header.stamp;
  const double delta_time = (current_time - previous_time_).seconds();

  // Mise à jour de l'état précédent
  previous_left_position_ = left_position;
  previous_right_position_ = right_position;
  previous_time_ = current_time;

  // Publication
  if (delta_time <= 0.0)
  {
    return;
  }

  publishMotionEstimate(delta_left, delta_right, delta_time, msg->header.stamp);
}

// Calcul et publication du mouvement
void DifferentialDriveNode::publishMotionEstimate(
  double delta_left,
  double delta_right,
  double delta_time,
  const builtin_interfaces::msg::Time& stamp
)
{
  // Distance parcourue par chaque roue
  // angle [rad] × rayon [m] = distance [m]
  const double distance_left = delta_left * wheel_radius_;
  const double distance_right = delta_right * wheel_radius_;

  // Mouvement du centre du robot
  const double delta_distance = (distance_right + distance_left) / 2.0;

  // Rotation du robot
  //
  // θ = (distance droite - distance gauche)
  //     / distance entre les roues
  const double delta_yaw = (distance_right - distance_left) / wheel_separation_;

  // Déplacement local
  //
  // On exprime le déplacement dans le repère du robot
  // (base_link).
  //
  // Pour une rotation pendant l'intervalle, on utilise
  // l'orientation moyenne.
  const double delta_x = delta_distance * std::cos(delta_yaw / 2.0);
  const double delta_y = delta_distance * std::sin(delta_yaw / 2.0);

  // Vitesses
  const double linear_velocity_x = delta_x / delta_time;
  const double linear_velocity_y = delta_y / delta_time;
  const double angular_velocity_z = delta_yaw / delta_time;

  // Message
  robot_interfaces::msg::MotionEstimate motion;

  motion.stamp = stamp;
  motion.delta_x = delta_x;
  motion.delta_y = delta_y;
  motion.delta_z = 0.0;

  motion.delta_roll = 0.0;
  motion.delta_pitch = 0.0;
  motion.delta_yaw = delta_yaw;

  motion.linear_velocity_x = linear_velocity_x;
  motion.linear_velocity_y = linear_velocity_y;
  motion.linear_velocity_z = 0.0;

  motion.angular_velocity_x = 0.0;
  motion.angular_velocity_y = 0.0;
  motion.angular_velocity_z = angular_velocity_z;

  // Publication
  motion_estimate_publisher_->publish(motion);
}