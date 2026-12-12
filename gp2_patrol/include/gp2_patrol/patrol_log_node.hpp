#pragma once

#include <chrono>
#include <functional>

#include <rclcpp/rclcpp.hpp>

#include <gp2_interfaces/msg/inspection_report.hpp>

namespace gp2_patrol {

/**
 * @brief This class is the patrol log node. It counts the inspection reports and logs the counts every 2 s.
 *
 * The timer callback sleeps for 1.5 s in place of real work, so it keeps a thread busy.
 * The subscription and the timer share the counts, so both stay in the default callback group.
 */
class PatrolLogNode : public rclcpp::Node {
  public:
    /**
     * @brief This constructor makes the subscription and the timer.
     *
     * The timer runs every 2 s.
     */
    PatrolLogNode()
        : rclcpp::Node{"patrol_log_node"},
          report_subscriber_{create_subscription<gp2_interfaces::msg::InspectionReport>(
              "inspection_report", 10,
              std::bind(&PatrolLogNode::on_report, this, std::placeholders::_1))},
          log_timer_{create_wall_timer(
              std::chrono::seconds{2},
              std::bind(&PatrolLogNode::on_log_timer, this))} {}

  private:
    /**
     * @brief This function adds one to the count of the result of the report.
     * @param report_message The inspection report from the mission node.
     */
    void on_report(const gp2_interfaces::msg::InspectionReport& report_message);

    /**
     * @brief This function sleeps 1.5 s in place of real work, then logs the counts.
     */
    void on_log_timer();

    int clear_count_{0};        // reports with the result clear
    int blocked_count_{0};      // reports with the result blocked
    int door_open_count_{0};    // reports with the result door open
    int door_closed_count_{0};  // reports with the result door closed
    int not_reached_count_{0};  // reports with the result not reached

    rclcpp::Subscription<gp2_interfaces::msg::InspectionReport>::SharedPtr
        report_subscriber_;
    rclcpp::TimerBase::SharedPtr log_timer_;
};

}  // namespace gp2_patrol
