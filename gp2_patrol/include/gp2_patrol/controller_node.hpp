#pragma once 

#include <chrono>
#include <functional>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <gp2_interfaces/msg/checkpoint_goal.hpp>

#include <rclcpp/rclcpp.hpp>

namespace gp2_patrol{

//Controller Node drives the ROSbot in Gazebo. 

class ControllerNode : public rclcpp::Node {
    public:
        ControllerNode() : rclcpp::Node{"controller_node"};

    private:
        void odometry_callback(const nav_msgs::msg::Odometry &msg);
        void control_callback();
        void publish_command(double linear_speed);
        

}
  

}