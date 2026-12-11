#include "gp2_patrol/operator_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<gp2_patrol::OperatorNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}