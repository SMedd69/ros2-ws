#include <rclcpp/rclcpp.hpp>

#include "differential_drive/differential_drive_node.hpp"


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<DifferentialDriveNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}