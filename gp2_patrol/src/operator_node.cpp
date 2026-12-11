#include "gp2_patrol/operator_node.hpp"

namespace gp2_patrol {

void OperatorNode::timer_callback() {
    double elapsed = (now() - start_time_).seconds();

    if (stage_ == 0 && elapsed >= 5.0) {
        send_command(gp2_interfaces::msg::PatrolCommand::RESUME);
        stage_++;
    } else if (stage_ == 1 && elapsed >= 15.0) {
        send_command(gp2_interfaces::msg::PatrolCommand::PAUSE);
        stage_++;
    } else if (stage_ == 2 && elapsed >= 20.0) {
        send_command(gp2_interfaces::msg::PatrolCommand::RESUME);
        stage_++;
    }
}

void OperatorNode::send_command(uint8_t command) {
    gp2_interfaces::msg::PatrolCommand msg;

    msg.header.stamp = now();
    msg.command = command;

    if (command == gp2_interfaces::msg::PatrolCommand::PAUSE) {
        msg.reason = "Operator requested pause";
    } else {
        msg.reason = "Operator requested resume";
    }

    publisher_->publish(msg);

    RCLCPP_INFO(get_logger(), "%s", msg.reason.c_str());
}

}