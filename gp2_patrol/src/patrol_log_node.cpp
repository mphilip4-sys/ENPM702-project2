/**
 * @file patrol_log_node.cpp
 * @author Austin Crawley (crawla@umd.edu)
 * @brief Definitions of the PatrolLogNode methods.
 */

#include "gp2_patrol/patrol_log_node.hpp"

#include <chrono>
#include <thread>

namespace gp2_patrol {

void PatrolLogNode::on_report(const gp2_interfaces::msg::InspectionReport &report) {
    if (report.result == gp2_interfaces::msg::InspectionReport::RESULT_CLEAR) {
        ++clear_count_;
    } else if (report.result == gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED) {
        ++blocked_count_;
    } else if (report.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN) {
        ++door_open_count_;
    } else if (report.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED) {
        ++door_closed_count_;
    } else if (report.result == gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED) {
        ++not_reached_count_;
    }
}

void PatrolLogNode::on_log_timer() {
    // This sleep stands in for real work. It is what makes one thread too few.
    std::this_thread::sleep_for(std::chrono::milliseconds{1500});
    RCLCPP_INFO_STREAM(get_logger(), "patrol log: clear " << clear_count_ << ", blocked "
                                                          << blocked_count_ << ", door open "
                                                          << door_open_count_ << ", door closed "
                                                          << door_closed_count_
                                                          << ", not reached "
                                                          << not_reached_count_);
}

} // namespace gp2_patrol
