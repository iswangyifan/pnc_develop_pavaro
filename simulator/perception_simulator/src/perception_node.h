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
#include "perception_msgs/msg/prediction_obstacles.hpp"
#include "rclcpp/rclcpp.hpp"
#include "simulator/hdmap_server_simulator/hdmap_interface/hdmap_interface.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode() : Node("perception_simulator") {
    object_command_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 10,
        std::bind(&PerceptionNode::ObjectCommandCallback, this,
                  std::placeholders::_1));

    object_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/perception_node/viz/object", 1);

    pred_object_pub_ =
        this->create_publisher<perception_msgs::msg::PredictionObstacles>(
            "/em/prediction", 1);

    object_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&PerceptionNode::ObjectTimerCallback, this));

    InitParam();
    hdmap_interface_ = HDMapInterface::GetInstance();
    if (!hdmap_interface_->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
      AERROR << "HDMap init failed !";
    }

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
  void ObjectCommandCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

 private:
  rclcpp::Publisher<perception_msgs::msg::PredictionObstacles>::SharedPtr
      pred_object_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      object_marker_pub_;
  rclcpp::TimerBase::SharedPtr object_timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      object_command_sub_;
  std::unordered_map<int, std::shared_ptr<Object>> objects_;
  int old_obj_size_ = 0;
  builtin_interfaces::msg::Time sim_time_;

  std::shared_ptr<HDMapInterface> hdmap_interface_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_PERCEPTION_NODE_H_