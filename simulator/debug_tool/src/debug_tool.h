/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "common/logger/logger.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_plot.h"

namespace deepway {
namespace simulator {

class DebugTool : public rclcpp::Node {
 public:
  DebugTool() : Node("debug_tool") {
    realtime_plot_ = std::make_unique<RealtimePlot>();
    debug_info_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/perception_node/debug/debug_info", 10,
        std::bind(&DebugTool::DebugInfoCallback, this, std::placeholders::_1));
    command_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 10,
        std::bind(&DebugTool::CommandCallback, this, std::placeholders::_1));
  }
  ~DebugTool() = default;

 private:
  void DebugInfoCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void CommandCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

 private:
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr debug_info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      command_sub_;
  std::unique_ptr<RealtimePlot> realtime_plot_;
  std::unordered_map<std::string, bool> chart_map_;
  int default_row_ = 4, default_col_ = 1;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_H_