#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gp2_interfaces/msg/checkpoint_feedback.hpp>
#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>

#include "gp2_patrol/checkpoints.hpp"

namespace gp2_patrol {
class ControllerNode : public rclcpp::Node {
public:
    ControllerNode()
        : rclcpp::Node{"controller_node"},
          kp_linear_{declare_parameter("kp_linear", 0.8)},
          kp_angular_{declare_parameter("kp_angular", 1.5)},
          max_linear_mps_{declare_parameter("max_linear_mps", 0.5)},
          max_angular_rps_{declare_parameter("max_angular_rps", 1.0)},
          distance_tolerance_m_{declare_parameter("distance_tolerance_m", 0.04)},
          yaw_tolerance_rad_{declare_parameter("yaw_tolerance_rad", 0.025)},
          cone_half_angle_deg_{declare_parameter("cone_half_angle_deg", 10.0)},
          forward_angle_rad_{declare_parameter("scan_forward_angle_rad", 0.0)},
          stop_range_m_{declare_parameter("stop_range_m", 0.35)},
          goal_timeout_s_{declare_parameter("goal_timeout_s", 90.0)},
          stamped_cmd_vel_{declare_parameter("stamped_cmd_vel", false)},
          checkpoint_ids_{declare_parameter("checkpoint_ids", std::vector<std::int64_t>{})},
          checkpoint_x_{declare_parameter("x", std::vector<double>{})},
          checkpoint_y_{declare_parameter("y", std::vector<double>{})},
          checkpoint_heading_{declare_parameter("heading", std::vector<double>{})},
          goal_subscriber_{create_subscription<gp2_interfaces::msg::CheckpointGoal>(
              "checkpoint_goal", 10,
              std::bind(&ControllerNode::goal_callback, this, std::placeholders::_1))},
          cancel_subscriber_{create_subscription<std_msgs::msg::Empty>(
              "cancel_goal", 10,
              std::bind(&ControllerNode::cancel_callback, this, std::placeholders::_1))},
          odometry_subscriber_{create_subscription<nav_msgs::msg::Odometry>(
              "odometry/filtered", 10,
              std::bind(&ControllerNode::odometry_callback, this, std::placeholders::_1))},
          scan_subscriber_{create_subscription<sensor_msgs::msg::LaserScan>(
              "scan", rclcpp::SensorDataQoS(),
              std::bind(&ControllerNode::scan_callback, this, std::placeholders::_1))},
          velocity_publisher_{stamped_cmd_vel_ ? nullptr
              : create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10)},
          stamped_velocity_publisher_{stamped_cmd_vel_
              ? create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10)
              : nullptr},
          feedback_publisher_{create_publisher<gp2_interfaces::msg::CheckpointFeedback>(
              "checkpoint_feedback", 10)},
          result_publisher_{create_publisher<gp2_interfaces::msg::CheckpointResult>(
              "checkpoint_result", 10)},
          control_timer_{create_wall_timer(std::chrono::milliseconds{50},
              std::bind(&ControllerNode::control_timer_callback, this))},
          feedback_timer_{create_wall_timer(std::chrono::milliseconds{500},
              std::bind(&ControllerNode::feedback_timer_callback, this))} {}

private:
    void goal_callback(const gp2_interfaces::msg::CheckpointGoal& msg);
    void cancel_callback(const std_msgs::msg::Empty& msg);
    void odometry_callback(const nav_msgs::msg::Odometry& msg);
    void scan_callback(const sensor_msgs::msg::LaserScan &scan);
    void control_timer_callback();
    void feedback_timer_callback();

    void publish_velocity(double linear_mps, double angular_rps);
    void final_finish(std::uint8_t outcome);
    void publish_result(std::uint32_t checkpoint_id, std::uint8_t outcome,
                        double final_distance_m);

    double kp_linear_;
    double kp_angular_;
    double max_linear_mps_;
    double max_angular_rps_;
    double distance_tolerance_m_;
    double yaw_tolerance_rad_;
    double cone_half_angle_deg_;
    double forward_angle_rad_;
    double stop_range_m_;
    double goal_timeout_s_;
    bool stamped_cmd_vel_;
    std::vector<std::int64_t> checkpoint_ids_;
    std::vector<double> checkpoint_x_;
    std::vector<double> checkpoint_y_;
    std::vector<double> checkpoint_heading_;

    std::optional<std::uint32_t> active_id_;
    Checkpoint target_{};
    std::optional<rclcpp::Time> goal_start_;

    std::optional<Pose2D> pose_;
    double forward_range_m_{std::numeric_limits<double>::infinity()};

    double distance_m_{0.0};
    double heading_error_rad_{0.0};

    rclcpp::Subscription<gp2_interfaces::msg::CheckpointGoal>::SharedPtr goal_subscriber_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_velocity_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointFeedback>::SharedPtr feedback_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointResult>::SharedPtr result_publisher_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr feedback_timer_;
};

}