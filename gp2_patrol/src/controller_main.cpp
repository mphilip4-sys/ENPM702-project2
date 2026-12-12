#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "gp2_patrol/controller_node.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<gp2_patrol::ControllerNode>());
    rclcpp::shutdown();
    return 0;
}

