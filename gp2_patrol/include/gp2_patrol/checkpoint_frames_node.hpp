#pragma once

#include <memory>
#include <vector>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>

namespace gp2_patrol {

class CheckpointFramesNode : public rclcpp::Node {
public:
    CheckpointFramesNode() : Node("checkpoint_frames_node") {
        declare_parameter("checkpoint_ids", std::vector<int64_t>{});
        declare_parameter("x", std::vector<double>{});
        declare_parameter("y", std::vector<double>{});
        declare_parameter("heading", std::vector<double>{});

        broadcaster_ =
            std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

        publish_frames();
    }

private:
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;

    void publish_frames();
};

} 