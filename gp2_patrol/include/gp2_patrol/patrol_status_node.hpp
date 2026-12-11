#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>
#include <gp2_interfaces/msg/patrol_command.hpp>

namespace gp2_patrol {

class PatrolStatusNode : public rclcpp::Node {
public:
    PatrolStatusNode() : Node("patrol_status_node") {
        publisher_ = create_publisher<gp2_interfaces::msg::PatrolStatus>(
            "patrol_status", 10);

        subscription_ = create_subscription<gp2_interfaces::msg::PatrolCommand>(
            "patrol_command", 10,
            [this](gp2_interfaces::msg::PatrolCommand::SharedPtr msg) {
                command_callback(msg);
            });

        timer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            [this]() {
                publish_status();
            });
    }

private:
    bool paused_{true};

    rclcpp::Publisher<gp2_interfaces::msg::PatrolStatus>::SharedPtr publisher_;
    rclcpp::Subscription<gp2_interfaces::msg::PatrolCommand>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    void command_callback(
        gp2_interfaces::msg::PatrolCommand::SharedPtr msg);

    void publish_status();
};

} 