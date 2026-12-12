#include "gp2_patrol/patrol_log_node.hpp"

#include <chrono>
#include <thread>

namespace gp2_patrol {

// This function runs for every report that comes in.
void PatrolLogNode::on_report(const gp2_interfaces::msg::InspectionReport& report_message) {
    if (report_message.result == gp2_interfaces::msg::InspectionReport::RESULT_CLEAR) {
        ++clear_count_;
    } else if (report_message.result == gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED) {
        ++blocked_count_;
    } else if (report_message.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN) {
        ++door_open_count_;
    } else if (report_message.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED) {
        ++door_closed_count_;
    } else if (report_message.result == gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED) {
        ++not_reached_count_;
    }
}

// This function runs every 2 s. It will want to sleep first.
void PatrolLogNode::on_log_timer() {
    std::this_thread::sleep_for(std::chrono::milliseconds{1500});  // This sleep stands in for real work. It is what makes one thread too few.
    RCLCPP_INFO_STREAM(get_logger(), "patrol log: clear " << clear_count_ << ", blocked "
                                                          << blocked_count_ << ", door open "
                                                          << door_open_count_ << ", door closed "
                                                          << door_closed_count_ << ", not reached "
                                                          << not_reached_count_);
}

}  // namespace gp2_patrol
