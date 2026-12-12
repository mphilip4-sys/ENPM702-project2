/**
 * @file mission_main.cpp
 * @author Austin Crawley (crawla@umd.edu)
 * @brief Runs mission_node and patrol_log_node in one MultiThreadedExecutor with 2 threads.
 */

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "gp2_patrol/mission_node.hpp"
#include "gp2_patrol/patrol_log_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    // I make both nodes here, so they can share one executor.
    auto mission_node{std::make_shared<gp2_patrol::MissionNode>()};
    auto patrol_log_node{std::make_shared<gp2_patrol::PatrolLogNode>()};

    // Two threads: while the log node sleeps for 1.5 s, the mission node still runs,
    // so a pause does not wait for the log.
    rclcpp::executors::MultiThreadedExecutor patrol_executor{rclcpp::ExecutorOptions{}, 2};
    patrol_executor.add_node(mission_node);
    patrol_executor.add_node(patrol_log_node);
    patrol_executor.spin();

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
