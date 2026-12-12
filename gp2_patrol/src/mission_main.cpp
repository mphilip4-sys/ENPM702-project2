#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "gp2_patrol/mission_node.hpp"
#include "gp2_patrol/patrol_log_node.hpp"

int main(int argc, char** argv) { // This is the main function and is the starting point to the program.
    rclcpp::init(argc, argv); // This starts up ROS 2.
    auto mission_node{std::make_shared<gp2_patrol::MissionNode>()}; // Here I am creating the MissionNode and storing it in a shared pointer.
    auto patrol_log_node{std::make_shared<gp2_patrol::PatrolLogNode>()}; // Here I am creating the PatrolLogNode and storing it in a shared pointer.
    rclcpp::executors::MultiThreadedExecutor patrol_executor{rclcpp::ExecutorOptions{}, 2};
    patrol_executor.add_node(mission_node);
    patrol_executor.add_node(patrol_log_node);
    patrol_executor.spin(); // This runs the executor. You need to control + C to stop it, or the mission node will stop after the last checkpoint.
    if (rclcpp::ok()) {
        rclcpp::shutdown(); // This shuts down ROS 2 after the spin ends.
    }
}
