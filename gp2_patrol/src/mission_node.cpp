#include "gp2_patrol/mission_node.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "gp2_patrol/geometry.hpp"

namespace gp2_patrol {

namespace {
// I gave each number a name instead of typing the number in the code.
constexpr std::int64_t door_kind{1}; // A checkpoint which is adoor.
constexpr double degrees_per_half_turn{180.0}; // This changes degrees into radians.

// This function gives the name of a result.
std::string result_name(std::uint8_t result) {
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN) {
        return "door open";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED) {
        return "door closed";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_CLEAR) {
        return "clear";
    }
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED) {
        return "blocked";
    }
    return "not reached";
}
}  // namespace

// This function runs when the operator sends a new patrol status.
void MissionNode::on_status(const gp2_interfaces::msg::PatrolStatus& status_message) {
    const bool was_paused{is_paused_};  // I keep the old value, so I can see if the status changed.
    is_paused_ = status_message.paused;

    if (!is_configured_ || is_patrol_complete_) {
        return;  // There is nothing to cancel or send.
    }

    if (!was_paused && is_paused_) {
        // The operator paused, so I cancel the goal that is running.
        if (is_goal_active_) {
            cancel_publisher_->publish(std_msgs::msg::Empty{});
            is_goal_active_ = false;
            RCLCPP_INFO_STREAM(get_logger(), "paused: goal for checkpoint "
                                                 << checkpoint_ids_[current_checkpoint_index_]
                                                 << " cancelled");
        }
    } else if (was_paused && !is_paused_) {
        // The operator resumed, so I send the same checkpoint again.
        RCLCPP_INFO_STREAM(get_logger(), "resumed");
        send_goal();
    }
}

// This function is the main part of the node. It runs when the controller sends the result of a goal.
void MissionNode::on_result(const gp2_interfaces::msg::CheckpointResult& result_message) {
    // 1: do nothing if there is no patrol to run
    if (!is_configured_ || is_patrol_complete_) {
        return;  // The parameters are wrong, or the patrol is done.
    }

    // 2: ignore the results that are not an outcome of the current checkpoint
    if (result_message.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED) {
        return;  // A cancelled goal is not an outcome to report, I send it again on the resume.
    }
    if (static_cast<std::int64_t>(result_message.checkpoint_id) !=
        checkpoint_ids_[current_checkpoint_index_]) {
        return;  // A result for another checkpoint is old, so I ignore it.
    }
    is_goal_active_ = false;

    // 3: decide the result of the checkpoint
    const double average_range_in_meters{average_range_ahead()};
    std::uint8_t report_result{gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED};
    if (result_message.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED) {
        report_result = decide_result(current_checkpoint_index_, average_range_in_meters);
    } else if (result_message.outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE) {
        report_result = gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
    }
    // Any other outcome (timed out or rejected) stays "not reached".

    // 4: report it, then go to the next checkpoint
    publish_report(report_result, average_range_in_meters);

    ++current_checkpoint_index_;  // The next checkpoint is the new target.
    if (current_checkpoint_index_ >= checkpoint_ids_.size()) {
        is_patrol_complete_ = true;  // There are no more checkpoints, so the patrol is done.
        RCLCPP_INFO_STREAM(get_logger(), "patrol complete");
    } else if (!is_paused_) {
        send_goal();
    }
}

// This function saves every scan, so the node can use the newest one when a goal ends.
void MissionNode::on_scan(const sensor_msgs::msg::LaserScan& scan_message) {
    latest_scan_ = scan_message;
    has_received_scan_ = true;  // Now the node has a range to look at.
}

// This function saves every camera image and the time it came in.
void MissionNode::on_image(const ros_gz_interfaces::msg::LogicalCameraImage& image_message) {
    latest_image_ = image_message;
    latest_image_time_ = now();  // I need this time to know if the image is too old.
    has_received_image_ = true;
}

// This function publishes the goal of the current checkpoint.
void MissionNode::send_goal() {
    if (!is_configured_ || is_goal_active_ || is_patrol_complete_) {
        return;  // There is no goal to send, or one is already running.
    }
    gp2_interfaces::msg::CheckpointGoal goal_message{};
    goal_message.header.stamp = now();  // This puts the current time in the message.
    goal_message.checkpoint_id =
        static_cast<std::uint32_t>(checkpoint_ids_[current_checkpoint_index_]);
    goal_publisher_->publish(goal_message);
    is_goal_active_ = true;  // The node waits for the result of this goal.
    RCLCPP_INFO_STREAM(get_logger(), "sent goal for checkpoint " << goal_message.checkpoint_id);
}

// This function averages the finite ranges of the beams in the cone straight ahead.
double MissionNode::average_range_ahead() const {
    const double no_range{std::numeric_limits<double>::quiet_NaN()};  // NaN means there is no range.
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
        const double off_center_in_radians{angle_difference(
            beam_angle_in_radians, scan_forward_angle_in_radians_)};  // This wraps the angle.
        if (std::abs(off_center_in_radians) > half_angle_in_radians) {
            continue;  // This beam is outside of the cone.
        }
        const double beam_range_in_meters{latest_scan_.ranges[beam_index]};
        if (!std::isfinite(beam_range_in_meters) || beam_range_in_meters < latest_scan_.range_min ||
            beam_range_in_meters > latest_scan_.range_max) {
            continue;  // This beam did not hit anything.
        }
        sum_in_meters += beam_range_in_meters;
        ++beam_count;
    }

    if (beam_count == 0) {
        return no_range;
    }
    return sum_in_meters / static_cast<double>(beam_count);
}

// This function decides what the average range means. A door is closed or open.
std::uint8_t MissionNode::decide_result(std::size_t checkpoint_index,
                                        double average_range_in_meters) const {
    const bool has_range{std::isfinite(average_range_in_meters)};
    if (checkpoint_kinds_[checkpoint_index] == door_kind) {
        // A closed door is a wall close to the doorway distance.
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

// This function checks if the name of a model starts with one of the ignored prefixes.
bool MissionNode::is_ignored_model(const std::string& model_name) const {
    for (const std::string& prefix : ignored_model_prefixes_) {
        if (model_name.starts_with(prefix)) {
            return true;
        }
    }
    return false;
}

// This function makes the list of the objects the camera sees.
std::vector<gp2_interfaces::msg::DetectedObject> MissionNode::find_objects() {
    std::vector<gp2_interfaces::msg::DetectedObject> objects{};
    if (!has_received_image_) {
        return objects;  // There is no camera, as with the stand-in robot.
    }
    const double image_age_in_seconds{(now() - latest_image_time_).seconds()};
    if (image_age_in_seconds > camera_max_age_in_seconds_) {
        RCLCPP_WARN_STREAM(get_logger(), "camera image is " << image_age_in_seconds
                                                            << " s old: no objects reported");
        return objects;  // An old image shows where the robot was.
    }

    for (const auto& model : latest_image_.model) {
        if (is_ignored_model(model.name)) {
            continue;  // This is a wall or any wall like object.
        }
        // The pose is in the camera frame, but I want it in the odom frame. I use the transform buffer to do that.
        geometry_msgs::msg::PointStamped point_in_camera{};
        point_in_camera.header.frame_id = latest_image_.header.frame_id.empty()
                                              ? "logical_camera_link"
                                              : latest_image_.header.frame_id;
        point_in_camera.point = model.pose.position;
        try {
            const auto point_in_odom{
                transform_buffer_.transform(point_in_camera, "odom", tf2::durationFromSec(0.1))};
            gp2_interfaces::msg::DetectedObject object{};
            object.name = model.name;
            object.position = point_in_odom.point;
            objects.push_back(object);
        } catch (const tf2::TransformException& error) {
            RCLCPP_WARN_STREAM(get_logger(), "object " << model.name
                                                       << " dropped: " << error.what());
        }
    }
    return objects;
}

// This function publishes the report of the current checkpoint and writes what it says in the log.
void MissionNode::publish_report(std::uint8_t result, double average_range_in_meters) {
    const bool has_range{std::isfinite(average_range_in_meters)};

    gp2_interfaces::msg::InspectionReport report_message{};
    report_message.header.stamp = now();
    report_message.checkpoint_id =
        static_cast<std::uint32_t>(checkpoint_ids_[current_checkpoint_index_]);
    report_message.result = result;
    report_message.range_m = has_range ? static_cast<float>(average_range_in_meters) : 0.0F;
    // A checkpoint the robot did not reach has no objects to report.
    if (result != gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED) {
        report_message.objects = find_objects();
    }
    report_publisher_->publish(report_message);

    const bool is_door{checkpoint_kinds_[current_checkpoint_index_] == door_kind};
    if (result == gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED) {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report_message.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room")
                                                       << "): not reached");
    } else if (has_range) {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report_message.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room") << "): "
                                                       << result_name(result) << ", average "
                                                       << std::fixed << std::setprecision(1)
                                                       << average_range_in_meters << " m");
    } else {
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report_message.checkpoint_id << " ("
                                                       << (is_door ? "door" : "room") << "): "
                                                       << result_name(result)
                                                       << ", no finite range");
    }

    if (!report_message.objects.empty()) {
        std::ostringstream object_list{};
        object_list << std::fixed << std::setprecision(2);
        for (const auto& object : report_message.objects) {
            object_list << " " << object.name << " (" << object.position.x << ", "
                        << object.position.y << ")";
        }
        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report_message.checkpoint_id
                                                       << " objects:" << object_list.str());
    }
}

}  // namespace gp2_patrol
