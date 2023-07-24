/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef HDMAP_SERVER_H_
#define HDMAP_SERVER_H_

#include "common/logger/logger.h"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_msgs/msg/em_lanes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "simulator/hdmap_server_simulator/hdmap_interface/hdmap_interface.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {

class HDMapServerNode : public rclcpp::Node {
 public:
  HDMapServerNode() : Node("hdmap_server_simulator") {
    hdmap_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            // "/hdmap/viz/hdmap_marker", 1);
            "/hdmap/viz/hdmap_marker",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    em_lane_pub_ =
        this->create_publisher<perception_msgs::msg::EmLanes>("/em/emlanes", 1);

    localization_sub_ =
        this->create_subscription<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", 10,
            std::bind(&HDMapServerNode::LocalizationCallback, this,
                      std::placeholders::_1));

    em_lane_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&HDMapServerNode::EMLaneTimerCallback, this));

    InitParam();
    hdmap_interface_ = HDMapInterface::GetInstance();
    if (!hdmap_interface_->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
      AERROR << "HDMap init failed !";
    }

    PublishHDMapMarker();
  }

  ~HDMapServerNode() = default;

 private:
  void InitParam();
  void LocalizationCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);
  void PublishHDMapMarker();
  void EMLaneTimerCallback();

 private:
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      hdmap_marker_pub_;
  rclcpp::Publisher<perception_msgs::msg::EmLanes>::SharedPtr em_lane_pub_;
  rclcpp::TimerBase::SharedPtr em_lane_timer_;
  std::shared_ptr<HDMapInterface> hdmap_interface_;
  localization_msgs::msg::LocalizeOutput loc_data_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DYNAMIC_MODEL_H_