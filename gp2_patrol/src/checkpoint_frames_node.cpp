#include "gp2_patrol/checkpoint_frames_node.hpp"

namespace gp2_patrol {

void CheckpointFramesNode::publish_frames() {
    auto ids = get_parameter("checkpoint_ids").as_integer_array();
    auto x = get_parameter("x").as_double_array();
    auto y = get_parameter("y").as_double_array();
    auto heading = get_parameter("heading").as_double_array();

    if (ids.empty() || ids.size() != x.size() ||
        ids.size() != y.size() || ids.size() != heading.size()) {
        RCLCPP_ERROR(get_logger(), "Invalid checkpoint parameters");
        return;
    }

    std::vector<geometry_msgs::msg::TransformStamped> transforms;

    for (size_t i = 0; i < ids.size(); i++) {
        geometry_msgs::msg::TransformStamped transform;

        transform.header.stamp = now();
        transform.header.frame_id = "odom";
        transform.child_frame_id =
            "checkpoint_" + std::to_string(ids[i]);

        transform.transform.translation.x = x[i];
        transform.transform.translation.y = y[i];
        transform.transform.translation.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, heading[i]);

        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();

        transforms.push_back(transform);

        RCLCPP_INFO(get_logger(), "Created checkpoint_%ld",
                    static_cast<long>(ids[i]));
    }

    broadcaster_->sendTransform(transforms);
}

}