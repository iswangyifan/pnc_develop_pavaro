/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef HDMAP_SERVER_H_
#define HDMAP_SERVER_H_

#include "common/logger/logger.h"
#include "localization_msgs/msg/localize_output.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "simulator/hdmap_server_simulator/hdmap_interface/hdmap_interface.h"

namespace deepway {
namespace simulator {

class HDMapServerNode : public rclcpp::Node {
 public:
  HDMapServerNode() : Node("hdmap_server_simulator") {
    hdmap_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/hdmap/viz/hdmap_marker", 1);

    localization_sub_ =
        this->create_subscription<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", 10,
            std::bind(&HDMapServerNode::LocalizationCallback, this,
                      std::placeholders::_1));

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

 private:
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      hdmap_marker_pub_;

  std::shared_ptr<HDMapInterface> hdmap_interface_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DYNAMIC_MODEL_H_