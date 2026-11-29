/*
Copyright 2023 Lance Drone Team
*/

#ifndef DRONE__POSE__HPP_
#define DRONE__POSE__HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

// px4 msgs:
#include <px4_msgs/msg/vehicle_odometry.hpp>
// ROS2 msgs:
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "DronePose/px4_clock.hpp"

namespace px4_autonav
{

class DronePose : public rclcpp::Node {
  public:

    explicit DronePose(const rclcpp::NodeOptions & options);

    ~DronePose(){};

  private:

    std::shared_ptr<nav_msgs::msg::Path> path_msg;
    bool pub_vel, pub_path, pub_pose;
    double path_min_dist;
    std::size_t path_max_poses;
    std::string base_frame, child_frame;
    // stamp: "px4" stamps the pose with the time PX4 measured it (timestamp_sample, mapped to
    // ROS time by px4_clock); "receive" with the time it arrived here (late by the transport).
    bool stamp_px4{true};
    Px4Clock px4_clock;
    bool clock_logged{false};
    double age_sum_ms{0.0};
    int age_count{0};

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vehicle_odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr vehicle_path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr vehicle_pose_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr vehicle_vel_pub_;

    void position_cb(
      const px4_msgs::msg::VehicleOdometry::SharedPtr odom_msg);
  };
}  // px4_autonav

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be
// discoverable when its library is being loaded into a running process.
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(px4_autonav::DronePose)

#endif  // DRONE__POSE__HPP_
