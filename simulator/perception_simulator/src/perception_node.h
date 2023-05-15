/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_PERCEPTION_NODE_H_
#define SIMULATOR_PERCEPTION_NODE_H_

#include <memory>
#include <vector>

#include "common/logger/logger.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "object.h"
#include "pnc_map/hdmap_server/hdmap_server.h"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode() : Node("perception_simulator") {
    start_simulation_flag_ = false;
    old_obj_size_ = 0;

    object_command_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 10,
        std::bind(&PerceptionNode::ObjectCommandCallback, this,
                  std::placeholders::_1));

    object_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/perception_node/viz/object", 1);

    hdmap_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/perception_node/viz/hdmap", 1);

    object_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&PerceptionNode::ObjectTimerCallback, this));

    InitParam();
    hdmap_server_ = pnc_map::HDMapServer::GetInstance();
    if (!hdmap_server_->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
      AERROR << "HDMap init failed !";
    }
    PublishHDMapMarker();

    /*****************************************/
    // debug_tool test topic
    debug_tool_test_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "/perception_node/debug/debug_info", 1);
    /*****************************************/
  }
  ~PerceptionNode() = default;

  /*****************************************/
  // debug_tool test topic
  void PublishDebugToolTestTopic();
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr debug_tool_test_pub_;
  /*****************************************/

 private:
  void InitParam();
  void ObjectTimerCallback();
  void UpdateObject();
  void PublishObject();
  void PublishObjectMarker();
  void PublishHDMapMarker();
  void ObjectCommandCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

 private:
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      object_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      hdmap_marker_pub_;
  rclcpp::TimerBase::SharedPtr object_timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      object_command_sub_;
  std::unordered_map<int, std::shared_ptr<Object>> objects_;
  std::vector<std::shared_ptr<Object>> running_objects_;
  bool start_simulation_flag_;
  int old_obj_size_;
  builtin_interfaces::msg::Time start_sim_time_, sim_time_;

  std::shared_ptr<pnc_map::HDMapServer> hdmap_server_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_PERCEPTION_NODE_H_