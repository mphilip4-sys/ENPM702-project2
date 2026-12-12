#include "gp2_patrol/controller_node.hpp"
#include "gp2_patrol/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace gp2_patrol {
void ControllerNode::goal_callback(const gp2_interfaces::msg::CheckpointGoal& msg) {
    const auto it{std::find(checkpoint_ids_.begin(), checkpoint_ids_.end(),
                            static_cast<std::int64_t>(msg.checkpoint_id))};
    const auto index{static_cast<std::size_t>(it - checkpoint_ids_.begin())};
    if (it == checkpoint_ids_.end() || index >= checkpoint_x_.size() ||
        index >= checkpoint_y_.size() || index >= checkpoint_heading_.size()) {
        RCLCPP_WARN(get_logger(), "No checkpoint %u: rejected", msg.checkpoint_id);
        publish_result(msg.checkpoint_id, gp2_interfaces::msg::CheckpointResult::OUTCOME_REJECTED, 0.0);
        return;
    }

    if (active_id_) {
        final_finish(gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED);
    }

    active_id_ = msg.checkpoint_id;
    target_ = Checkpoint{checkpoint_x_[index], checkpoint_y_[index], checkpoint_heading_[index]};
    goal_start_ = pose_ ? std::optional<rclcpp::Time>{now()} : std::nullopt;
    RCLCPP_INFO(get_logger(), "Driving to checkpoint %u", msg.checkpoint_id);
}

void ControllerNode::cancel_callback(const std_msgs::msg::Empty&) {
    if (!active_id_) {
        return;
    }
    final_finish(gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED);
}

void ControllerNode::odometry_callback(const nav_msgs::msg::Odometry& msg) {
    const auto& position = msg.pose.pose.position;
    
    pose_ = Pose2D{position.x, position.y, yaw_from_quaternion(msg.pose.pose.orientation)};

    if (active_id_ && !goal_start_) {
        goal_start_ = now();
    }
}

void ControllerNode::scan_callback(
    const sensor_msgs::msg::LaserScan &scan) {
    const double half_angle_rad{cone_half_angle_deg_ * std::numbers::pi / 180.0};
    double sum_m{0.0};
    std::size_t count{0};
    for (std::size_t i{0}; i < scan.ranges.size(); ++i) {
        const double range_m{scan.ranges[i]};
        if (!std::isfinite(range_m)) {
            continue;
        }
        const double angle_rad{scan.angle_min +
                               static_cast<double>(i) * scan.angle_increment};
        const double off_axis_rad{angle_difference(angle_rad, forward_angle_rad_)};
        if (std::abs(off_axis_rad) <= half_angle_rad) {
            sum_m += range_m;
            ++count;
        }
    }
    forward_range_m_ = count > 0 ? sum_m / static_cast<double>(count) : std::numeric_limits<double>::infinity();
}

void ControllerNode::control_timer_callback() {
    if (!active_id_ || !pose_ || !goal_start_) {
        return;
    }

    if (forward_range_m_ < stop_range_m_) {

        RCLCPP_WARN(get_logger(), "Obstacle at %.2f m: stopping", forward_range_m_);
        final_finish(gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE);
        return;
    }

    if ((now() - *goal_start_).seconds() > goal_timeout_s_) {

        RCLCPP_WARN(get_logger(), "Goal timed out after %.0f s", goal_timeout_s_);
        final_finish(gp2_interfaces::msg::CheckpointResult::OUTCOME_TIMED_OUT);
        return;
    }

    distance_m_ = distance_between(pose_->x, pose_->y, target_.x, target_.y);
    const double bearing_error{angle_difference(bearing_between(pose_->x, pose_->y, target_.x, target_.y), pose_->yaw)};

    const double final_heading_error{angle_difference(target_.heading, pose_->yaw)};

    if (distance_m_ <= distance_tolerance_m_ &&
        std::abs(final_heading_error) <= yaw_tolerance_rad_) {
        final_finish(gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED);
        return;
    }

    double linear{0.0};
    double angular{0.0};
    if (distance_m_ <= distance_tolerance_m_) {
        heading_error_rad_ = final_heading_error;
        angular = kp_angular_ * heading_error_rad_;
    } else {
        heading_error_rad_ = bearing_error;
        angular = kp_angular_ * heading_error_rad_;
        linear = std::min(kp_linear_ * distance_m_, max_linear_mps_) * std::max(0.0, std::cos(heading_error_rad_));
    }
    angular = std::clamp(angular, -max_angular_rps_, max_angular_rps_);
    publish_velocity(linear, angular);
}

void ControllerNode::feedback_timer_callback() {
    if (!active_id_ || !pose_ || !goal_start_) {
        return;
    }
    gp2_interfaces::msg::CheckpointFeedback feedback{};
    feedback.header.stamp = now();
    feedback.header.frame_id = "odom";
    feedback.checkpoint_id = *active_id_;
    feedback.distance_left_m = static_cast<float>(distance_m_);
    feedback.heading_error_rad = static_cast<float>(heading_error_rad_);
    feedback_publisher_->publish(feedback);
}

void ControllerNode::publish_velocity(double linear_mps, double angular_rps) {
    if (stamped_cmd_vel_) {
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = now();
        cmd.header.frame_id = "base_link";
        cmd.twist.linear.x = linear_mps;
        cmd.twist.angular.z = angular_rps;
        stamped_velocity_publisher_->publish(cmd);
    } else {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = linear_mps;
        cmd.angular.z = angular_rps;
        velocity_publisher_->publish(cmd);
    }
}

void ControllerNode::final_finish(std::uint8_t outcome) {
    publish_velocity(0.0, 0.0);
    if (active_id_) {
        const double final_distance_m{pose_ ? distance_between(pose_->x, pose_->y, target_.x, target_.y) : 0.0};
        publish_result(*active_id_, outcome, final_distance_m);
    }
    active_id_.reset();
    goal_start_.reset();
}

void ControllerNode::publish_result(std::uint32_t checkpoint_id, std::uint8_t outcome, double final_distance_m) {

    gp2_interfaces::msg::CheckpointResult result{};
    result.header.stamp = now();
    result.header.frame_id = "odom";
    result.checkpoint_id = checkpoint_id;
    result.outcome = outcome;
    result.final_distance_m = static_cast<float>(final_distance_m);
    result_publisher_->publish(result);


}

}