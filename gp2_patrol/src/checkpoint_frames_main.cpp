#include "gp2_patrol/checkpoint_frames_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<gp2_patrol::CheckpointFramesNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}