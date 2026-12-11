#include "gp2_patrol/patrol_status_node.hpp"

namespace gp2_patrol {

void PatrolStatusNode::command_callback(
    gp2_interfaces::msg::PatrolCommand::SharedPtr msg) {

    if (msg->command == gp2_interfaces::msg::PatrolCommand::PAUSE) {
        paused_ = true;
    } else if (msg->command == gp2_interfaces::msg::PatrolCommand::RESUME) {
        paused_ = false;
    }
}

void PatrolStatusNode::publish_status() {
    gp2_interfaces::msg::PatrolStatus msg;
    msg.paused = paused_;
    publisher_->publish(msg);
}

} // namespace gp2_patrol