/**
 * @file mission_node.hpp
 * @author Austin Crawley (crawla@umd.edu)
 * @brief Declaration of MissionNode, which sends the checkpoint goals and decides each result.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/logical_camera_image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>
#include <gp2_interfaces/msg/detected_object.hpp>
#include <gp2_interfaces/msg/inspection_report.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>

namespace gp2_patrol {

/**
 * @brief Sends goal 1, 2, ... on checkpoint_goal, one at a time, and reports each checkpoint.
 *
 * The node sends the next goal only when the result of the last one arrives on
 * checkpoint_result. It never blocks: every step runs in a callback. On a pause it
 * publishes on cancel_goal, and on a resume it sends the same checkpoint again.
 *
 * After each decision it also looks at the logical camera, keeps the models that are
 * objects, and moves their positions to odom with tf2.
 */
class MissionNode : public rclcpp::Node {
  public:
    /**
     * @brief Declares and reads the parameters, then creates the publishers and subscribers.
     */
    MissionNode() : rclcpp::Node{"mission_node"}, buffer_{get_clock()}, listener_{buffer_} {
        // I declare each parameter with a default, then read what the YAML file gave me.
        declare_parameter<std::vector<std::int64_t>>("checkpoint_ids", std::vector<std::int64_t>{});
        declare_parameter<std::vector<std::int64_t>>("kind", std::vector<std::int64_t>{});
        declare_parameter<std::vector<double>>("doorway_distance_m", std::vector<double>{});
        declare_parameter<double>("cone_half_angle_deg", 10.0);
        declare_parameter<double>("door_tolerance_m", 0.4);
        declare_parameter<double>("blocked_range_m", 1.0);
        declare_parameter<double>("scan_forward_angle_rad", 0.0);
        declare_parameter<double>("camera_max_age_s", 1.0);
        // The camera also lists walls, floor pads, doors and the robot. A model whose name
        // starts with one of these is not an object.
        declare_parameter<std::vector<std::string>>(
            "ignored_model_prefixes",
            std::vector<std::string>{"wall", "checkpoint_pad", "door", "floor", "patrol_cam",
                                     "rosbot", "logical_camera_rig"});

        checkpoint_ids_ = get_parameter("checkpoint_ids").as_integer_array();
        checkpoint_kinds_ = get_parameter("kind").as_integer_array();
        doorway_distances_in_meters_ = get_parameter("doorway_distance_m").as_double_array();
        cone_half_angle_in_degrees_ = get_parameter("cone_half_angle_deg").as_double();
        door_tolerance_in_meters_ = get_parameter("door_tolerance_m").as_double();
        blocked_range_in_meters_ = get_parameter("blocked_range_m").as_double();
        scan_forward_angle_in_radians_ = get_parameter("scan_forward_angle_rad").as_double();
        camera_max_age_in_seconds_ = get_parameter("camera_max_age_s").as_double();
        ignored_model_prefixes_ = get_parameter("ignored_model_prefixes").as_string_array();

        // The three lists must describe the same checkpoints, or I cannot patrol.
        is_configured_ = !checkpoint_ids_.empty() &&
                         checkpoint_kinds_.size() == checkpoint_ids_.size() &&
                         doorway_distances_in_meters_.size() == checkpoint_ids_.size();
        if (!is_configured_) {
            RCLCPP_ERROR_STREAM(get_logger(), "checkpoint_ids, kind and doorway_distance_m "
                                              "must be lists of the same length");
        }

        goal_publisher_ =
            create_publisher<gp2_interfaces::msg::CheckpointGoal>("checkpoint_goal", 10);
        cancel_publisher_ = create_publisher<std_msgs::msg::Empty>("cancel_goal", 10);
        report_publisher_ =
            create_publisher<gp2_interfaces::msg::InspectionReport>("inspection_report", 10);

        status_subscriber_ = create_subscription<gp2_interfaces::msg::PatrolStatus>(
            "patrol_status", 10, std::bind(&MissionNode::on_status, this, std::placeholders::_1));
        result_subscriber_ = create_subscription<gp2_interfaces::msg::CheckpointResult>(
            "checkpoint_result", 10,
            std::bind(&MissionNode::on_result, this, std::placeholders::_1));
        // The scan uses the sensor QoS, so it matches a robot that publishes best effort.
        scan_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS{},
            std::bind(&MissionNode::on_scan, this, std::placeholders::_1));
        // With the stand-in robot no image ever arrives, and the reports have no objects.
        image_subscriber_ = create_subscription<ros_gz_interfaces::msg::LogicalCameraImage>(
            "logical_camera", rclcpp::SensorDataQoS{},
            std::bind(&MissionNode::on_image, this, std::placeholders::_1));
    }

  private:
    /** @brief Keeps the paused flag, cancels the goal on a pause, resends it on a resume. */
    void on_status(const gp2_interfaces::msg::PatrolStatus &status);

    /** @brief Decides the result of a finished goal, reports it and moves to the next one. */
    void on_result(const gp2_interfaces::msg::CheckpointResult &result);

    /** @brief Keeps the latest scan. */
    void on_scan(const sensor_msgs::msg::LaserScan &scan);

    /** @brief Keeps the latest logical camera image and the time it arrived. */
    void on_image(const ros_gz_interfaces::msg::LogicalCameraImage &image);

    /** @brief Publishes the goal of the current checkpoint. */
    void send_goal();

    /**
     * @brief Averages the finite ranges in the cone straight ahead.
     * @return The average in meters, or NaN when there is no scan or no finite range.
     */
    double average_range_ahead() const;

    /**
     * @brief Decides what the average range means at one checkpoint.
     * @param checkpoint_index Position of the checkpoint in the parameter lists.
     * @param average_range_in_meters The cone average, which may be NaN.
     * @return One of the InspectionReport RESULT_ constants.
     */
    std::uint8_t decide_result(std::size_t checkpoint_index, double average_range_in_meters) const;

    /** @return True when the model name starts with one of ignored_model_prefixes. */
    bool is_ignored_model(const std::string &model_name) const;

    /**
     * @brief Finds the objects in the latest camera image and moves them to odom with tf2.
     * @return The objects, or an empty list when the image is missing or too old.
     */
    std::vector<gp2_interfaces::msg::DetectedObject> find_objects();

    /** @brief Publishes and logs the InspectionReport of the current checkpoint. */
    void publish_report(std::uint8_t result, double average_range_in_meters);

    std::vector<std::int64_t> checkpoint_ids_{};
    std::vector<std::int64_t> checkpoint_kinds_{};
    std::vector<double> doorway_distances_in_meters_{};
    double cone_half_angle_in_degrees_{10.0};
    double door_tolerance_in_meters_{0.4};
    double blocked_range_in_meters_{1.0};
    double scan_forward_angle_in_radians_{0.0};
    double camera_max_age_in_seconds_{1.0};
    std::vector<std::string> ignored_model_prefixes_{};

    bool is_configured_{false};
    bool is_paused_{true}; // the patrol starts paused
    bool is_goal_active_{false};
    bool is_patrol_complete_{false};
    bool has_received_scan_{false};
    std::size_t current_checkpoint_index_{0};
    sensor_msgs::msg::LaserScan latest_scan_{};
    bool has_received_image_{false};
    rclcpp::Time latest_image_time_{0, 0, RCL_ROS_TIME};
    ros_gz_interfaces::msg::LogicalCameraImage latest_image_{};

    rclcpp::Publisher<gp2_interfaces::msg::CheckpointGoal>::SharedPtr goal_publisher_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::InspectionReport>::SharedPtr report_publisher_;
    rclcpp::Subscription<gp2_interfaces::msg::PatrolStatus>::SharedPtr status_subscriber_;
    rclcpp::Subscription<gp2_interfaces::msg::CheckpointResult>::SharedPtr result_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
    rclcpp::Subscription<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr
        image_subscriber_;

    tf2_ros::Buffer buffer_;              // keeps the transforms
    tf2_ros::TransformListener listener_; // fills the buffer
};

} // namespace gp2_patrol
