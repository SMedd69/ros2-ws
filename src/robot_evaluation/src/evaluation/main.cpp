#include <rclcpp/rclcpp.hpp>
#include <memory>

#include "evaluation/evaluation_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<EvaluationNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}