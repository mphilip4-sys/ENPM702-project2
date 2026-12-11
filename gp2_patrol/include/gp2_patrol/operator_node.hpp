#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <gp2_interfaces/msg/patrol_command.hpp>

namespace gp2_patrol {

class OperatorNode : public rclcpp::Node {
public:
    OperatorNode() : Node("operator_node") {
        publisher_ = create_publisher<gp2_interfaces::msg::PatrolCommand>(
            "patrol_command", 10);

        start_time_ = now();

        timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() {
                timer_callback();
            });
    }

private:
    rclcpp::Publisher<gp2_interfaces::msg::PatrolCommand>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Time start_time_;
    int stage_{0};

    void timer_callback();
    void send_command(uint8_t command);
};

}