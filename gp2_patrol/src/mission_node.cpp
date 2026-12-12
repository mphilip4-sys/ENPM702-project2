/**
 * @file mission_node.cpp
 * @author Austin Crawley (crawla@umd.edu)
 * @brief Definitions of the MissionNode methods.
 */

#include "gp2_patrol/mission_node.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <string>

#include "gp2_patrol/geometry.hpp"

namespace gp2_patrol {

namespace {

constexpr std::int64_t door_kind{1};
constexpr double degrees_per_half_turn{180.0};

// The name of a result, for the log.
std::string result_name(std::uint8_t result) {
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_CLEAR) {
        return "clear";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED) {
        return "blocked";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN) {
        return "door open";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED) {
        return "door closed";
    }
    return "not reached";
}

} // namespace

void MissionNode::on_status(const gp2_interfaces::msg::PatrolStatus &status) {
    const bool was_paused{is_paused_};
    is_paused_ = status.paused;

    if (!is_configured_ || is_patrol_complete_) {
        return;
    }

    if (!was_paused && is_paused_) {
        // The operator paused: cancel the goal that is running.
        if (is_goal_active_) {
            cancel_publisher_->publish(std_msgs::msg::Empty{});
            is_goal_active_ = false;
            RCLCPP_INFO_STREAM(get_logger(), "paused: goal for checkpoint "
                                                 << checkpoint_ids_[current_checkpoint_index_]
                                                 << " cancelled");
        }
    } else if (was_paused && !is_paused_) {
        // The operator resumed: send the same checkpoint again.
        RCLCPP_INFO_STREAM(get_logger(), "resumed");
        send_goal();
    }
}

void MissionNode::on_result(const gp2_interfaces::msg::CheckpointResult &result) {
    if (!is_configured_ || is_patrol_complete_) {
        return;
    }
    // A cancelled goal is not an outcome to report: I send it again on the resume.
    if (result.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED) {
        return;
    }
    // A result for another checkpoint is old, so I ignore it.
    if (static_cast<std::int64_t>(result.checkpoint_id) !=
        checkpoint_ids_[current_checkpoint_index_]) {
        return;
    }
    is_goal_active_ = false;

    const double average_range_in_meters{average_range_ahead()};
    std::uint8_t report_result{gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED};
    if (result.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED) {
        report_result = decide_result(current_checkpoint_index_, average_range_in_meters);
    } else if (result.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE) {
        report_result = gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
    }
    // Any other outcome (timed out or rejected) stays "not reached".

    publish_report(report_result, average_range_in_meters);

    ++current_checkpoint_index_;
    if (current_checkpoint_index_ >= checkpoint_ids_.size()) {
        is_patrol_complete_ = true;
        RCLCPP_INFO_STREAM(get_logger(), "patrol complete");
    } else if (!is_paused_) {
        send_goal();
    }
}

void MissionNode::on_scan(const sensor_msgs::msg::LaserScan &scan) {
    latest_scan_ = scan;
    has_received_scan_ = true;
}

void MissionNode::send_goal() {
    if (!is_configured_ || is_goal_active_ || is_patrol_complete_) {
        return;
    }
    gp2_interfaces::msg::CheckpointGoal goal{};
    goal.header.stamp = now();
    goal.checkpoint_id = static_cast<std::uint32_t>(checkpoint_ids_[current_checkpoint_index_]);
    goal_publisher_->publish(goal);
    is_goal_active_ = true;
    RCLCPP_INFO_STREAM(get_logger(), "sent goal for checkpoint " << goal.checkpoint_id);
}

double MissionNode::average_range_ahead() const {
    const double no_range{std::numeric_limits<double>::quiet_NaN()};
    if (!has_received_scan_) {
        return no_range;
    }

    const double half_angle_in_radians{cone_half_angle_in_degrees_ * std::numbers::pi /
                                       degrees_per_half_turn};
    double sum_in_meters{0.0};
    std::size_t beam_count{0};
    for (std::size_t beam_index{0}; beam_index < latest_scan_.ranges.size(); ++beam_index) {
        const double beam_angle_in_radians{latest_scan_.angle_min +
                                           static_cast<double>(beam_index) *
                                               latest_scan_.angle_increment};
        // angle_difference wraps the angle, so a beam at -pi and one at +pi are both "ahead".
        const double off_center_in_radians{
            angle_difference(beam_angle_in_radians, scan_forward_angle_in_radians_)};
        if (std::abs(off_center_in_radians) > half_angle_in_radians) {
            continue;
        }
        const double beam_range_in_meters{latest_scan_.ranges[beam_index]};
        if (!std::isfinite(beam_range_in_meters) || beam_range_in_meters < latest_scan_.range_min ||
            beam_range_in_meters > latest_scan_.range_max) {
            continue;
        }
        sum_in_meters += beam_range_in_meters;
        ++beam_count;
    }

    if (beam_count == 0) {
        return no_range;
    }
    return sum_in_meters / static_cast<double>(beam_count);
}

std::uint8_t MissionNode::decide_result(std::size_t checkpoint_index,
                                        double average_range_in_meters) const {
    const bool has_range{std::isfinite(average_range_in_meters)};
    if (checkpoint_kinds_[checkpoint_index] == door_kind) {
        // A closed door is a wall close to the doorway distance. A longer range or no range
        // means the robot sees through the doorway.
        if (has_range && average_range_in_meters <= doorway_distances_in_meters_[checkpoint_index] +
                                                        door_tolerance_in_meters_) {
            return gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED;
        }
        return gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN;
    }
    if (has_range && average_range_in_meters < blocked_range_in_meters_) {
        return gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
    }
    return gp2_interfaces::msg::InspectionReport::RESULT_CLEAR;
}

void MissionNode::publish_report(std::uint8_t result, double average_range_in_meters) {
    const bool has_range{std::isfinite(average_range_in_meters)};

    gp2_interfaces::msg::InspectionReport report{};
    report.header.stamp = now();
    report.checkpoint_id =
        static_cast<std::uint32_t>(checkpoint_ids_[current_checkpoint_index_]);
    report.result = result;
    report.range_m = has_range ? static_cast<float>(average_range_in_meters) : 0.0F;
    report_publisher_->publish(report);

    const bool is_door{checkpoint_kinds_[current_checkpoint_index_] == door_kind};
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED) {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room")
                                                       << "): not reached");
    } else if (has_range) {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room") << "): "
                                                       << result_name(result) << ", average "
                                                       << std::fixed << std::setprecision(1)
                                                       << average_range_in_meters << " m");
    } else {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room") << "): "
                                                       << result_name(result)
                                                       << ", no finite range");
    }
}

} // namespace gp2_patrol
