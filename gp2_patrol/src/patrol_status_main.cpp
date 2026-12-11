#include "gp2_patrol/patrol_status_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<gp2_patrol::PatrolStatusNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}