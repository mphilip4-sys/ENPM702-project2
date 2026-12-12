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

/** @brief This class is the mission node. It sends the checkpoint goals one at a time and calculates the result.
 *
 * The node sends the next goal only if the result of the last one comes in on checkpoint_result.
 * On a pause it publishes on cancel_goal, and on a resume it sends the same checkpoint again. */
class MissionNode : public rclcpp::Node {
  public:
    /** * @brief This constructor declares and reads the parameters, then makes the publishers and the subscriptions. */
    MissionNode()
        : rclcpp::Node{"mission_node"},
          goal_publisher_{
              create_publisher<gp2_interfaces::msg::CheckpointGoal>("checkpoint_goal", 10)},
          cancel_publisher_{create_publisher<std_msgs::msg::Empty>("cancel_goal", 10)},
          report_publisher_{
              create_publisher<gp2_interfaces::msg::InspectionReport>("inspection_report", 10)},
          status_subscriber_{create_subscription<gp2_interfaces::msg::PatrolStatus>(
              "patrol_status", 10,
              std::bind(&MissionNode::on_status, this, std::placeholders::_1))},
          result_subscriber_{create_subscription<gp2_interfaces::msg::CheckpointResult>(
              "checkpoint_result", 10,
              std::bind(&MissionNode::on_result, this, std::placeholders::_1))},
          scan_subscriber_{create_subscription<sensor_msgs::msg::LaserScan>(
              "scan", rclcpp::SensorDataQoS{},
              std::bind(&MissionNode::on_scan, this, std::placeholders::_1))},
          image_subscriber_{create_subscription<ros_gz_interfaces::msg::LogicalCameraImage>(
              "logical_camera", rclcpp::SensorDataQoS{},
              std::bind(&MissionNode::on_image, this, std::placeholders::_1))},
          transform_buffer_{get_clock()},
          transform_listener_{transform_buffer_} {

        // I declare each parameter with a default, then I read what the YAML file gave me.
        declare_parameter<std::vector<std::int64_t>>("checkpoint_ids", std::vector<std::int64_t>{});
        declare_parameter<std::vector<std::int64_t>>("kind", std::vector<std::int64_t>{});
        declare_parameter<std::vector<double>>("doorway_distance_m", std::vector<double>{});
        declare_parameter<double>("cone_half_angle_deg", 10.0);
        declare_parameter<double>("door_tolerance_m", 0.4);
        declare_parameter<double>("blocked_range_m", 1.0);
        declare_parameter<double>("scan_forward_angle_rad", 0.0);
        declare_parameter<double>("camera_max_age_s", 1.0);

        // The camera also lists walls, floor pads, doors and the robot. A model with a name that starts with one of these is not an object.
        declare_parameter<std::vector<std::string>>(
            "ignored_model_prefixes",
            std::vector<std::string>{"wall", "checkpoint_pad", "door", "floor", "patrol_cam",
                                     "rosbot", "logical_camera_rig"});


       // I read the parameters that were set in the YAML file.
        checkpoint_ids_ = get_parameter("checkpoint_ids").as_integer_array();
        checkpoint_kinds_ = get_parameter("kind").as_integer_array();
        doorway_distances_in_meters_ = get_parameter("doorway_distance_m").as_double_array();
        cone_half_angle_in_degrees_ = get_parameter("cone_half_angle_deg").as_double();
        door_tolerance_in_meters_ = get_parameter("door_tolerance_m").as_double();
        blocked_range_in_meters_ = get_parameter("blocked_range_m").as_double();
        scan_forward_angle_in_radians_ = get_parameter("scan_forward_angle_rad").as_double();
        camera_max_age_in_seconds_ = get_parameter("camera_max_age_s").as_double();
        ignored_model_prefixes_ = get_parameter("ignored_model_prefixes").as_string_array();

        // The three lists must describe the same checkpoints.
        is_configured_ = !checkpoint_ids_.empty() &&
                         checkpoint_kinds_.size() == checkpoint_ids_.size() &&
                         doorway_distances_in_meters_.size() == checkpoint_ids_.size();
        if (!is_configured_) {
            RCLCPP_ERROR_STREAM(get_logger(), "checkpoint_ids, kind and doorway_distance_m "
                                              "must be lists of the same length");
        }
    }

  private:
    /**
     * @brief This function saves the paused flag
     * @param status_message The patrol status from the operator.
     */
    void on_status(const gp2_interfaces::msg::PatrolStatus& status_message);

    /**
     * @brief This function decides the result of a finished goal.
     * @param result_message The result of the goal from the controller.
     */
    void on_result(const gp2_interfaces::msg::CheckpointResult& result_message);

    /**
     * @brief This function saves the latest scan.
     * @param scan_message The lidar scan.
     */
    void on_scan(const sensor_msgs::msg::LaserScan& scan_message);

    /**
     * @brief This function saves the latest logical camera image and the time it came in.
     * @param image_message The logical camera imagee.
     */
    void on_image(const ros_gz_interfaces::msg::LogicalCameraImage& image_message);

    /**
     * @brief This function publishes the goal of the current checkpoint.
     */
    void send_goal();

    /**
     * @brief This function averages the finite ranges in the cone straight ahead.
     * @return The average in meters.
     */
    double average_range_ahead() const;

    /**
     * @brief This function decides what the average range means at one checkpoint.
     * @param checkpoint_index The position of the checkpoint in the parameter lists.
     * @param average_range_in_meters The average of the cone
     * @return One of the RESULT_ constants of Report.
     */
    std::uint8_t decide_result(std::size_t checkpoint_index, double average_range_in_meters) const;

    /**
     * @brief This function checks if a model is something that is not an object.
     * @param model_name The name of the model from the camera.
     * @return This will be true if the name starts with one of the ignored_model_prefixes.
     */
    bool is_ignored_model(const std::string& model_name) const;

    /**
     * @brief This function finds the objects in the latest camera image and moves them.
     * @return The objects or an empty list that depends on the image..
     */
    std::vector<gp2_interfaces::msg::DetectedObject> find_objects();

    /**
     * @brief This function publishes and logs the report of the current checkpoint.
     * @param result The result of the checkpoint
     * @param average_range_in_meters The average of the cone.
     */
    void publish_report(std::uint8_t result, double average_range_in_meters);

    std::vector<std::int64_t> checkpoint_ids_{}; // the ids of the checkpoints, in patrol order
    std::vector<std::int64_t> checkpoint_kinds_{}; // 0 is a room, 1 is a door
    std::vector<double> doorway_distances_in_meters_{}; // range to a closed door, in m
    double cone_half_angle_in_degrees_{10.0}; // half of the width of the cone, in deg
    double door_tolerance_in_meters_{0.4}; // extra range that still counts as closed, in m
    double blocked_range_in_meters_{1.0}; // a room is blocked below this range, in m
    double scan_forward_angle_in_radians_{0.0}; // forward direction in the lidar frame, in rad
    double camera_max_age_in_seconds_{1.0}; // an older image will not be used, in s
    std::vector<std::string> ignored_model_prefixes_{}; // names that start like this are not objects

    bool is_configured_{false}; // true if the three lists have the same length
    bool is_paused_{true}; // true between a pause and a resume, the patrol starts paused
    bool is_goal_active_{false}; // true between a goal and its result
    bool is_patrol_complete_{false}; // true after the last report
    bool has_received_scan_{false}; // true after the first scan
    bool has_received_image_{false}; // true after the first camera image
    std::size_t current_checkpoint_index_{0}; // checkpoint being driven to, 0 to 3
    sensor_msgs::msg::LaserScan latest_scan_{}; // the newest scan
    ros_gz_interfaces::msg::LogicalCameraImage latest_image_{}; // the newest camera image
    rclcpp::Time latest_image_time_{0, 0, RCL_ROS_TIME}; // when the newest camera image came in

    rclcpp::Publisher<gp2_interfaces::msg::CheckpointGoal>::SharedPtr
        goal_publisher_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr
        cancel_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::InspectionReport>::SharedPtr
        report_publisher_;
    rclcpp::Subscription<gp2_interfaces::msg::PatrolStatus>::SharedPtr
        status_subscriber_;
    rclcpp::Subscription<gp2_interfaces::msg::CheckpointResult>::SharedPtr
        result_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
        scan_subscriber_;
    rclcpp::Subscription<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr
        image_subscriber_;

    tf2_ros::Buffer transform_buffer_; // keeps all the transforms
    tf2_ros::TransformListener transform_listener_; // fills the buffer
};

}  // namespace gp2_patrol
