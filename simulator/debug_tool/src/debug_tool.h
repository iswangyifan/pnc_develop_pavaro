/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "common/logger/logger.h"
#include "matplotlibcpp.h"
#include "planning_msgs/msg/planning.hpp"
#include "rclcpp/rclcpp.hpp"

namespace plt = matplotlibcpp;

namespace deepway {
namespace simulator {

class DebugTool : public rclcpp::Node {
 public:
  DebugTool() : Node("debug_tool") {
    debug_info_sub_ = this->create_subscription<planning_msgs::msg::Planning>(
        "/pnc/planning", 10,
        std::bind(&DebugTool::DebugInfoCallback, this, std::placeholders::_1));
  }
  ~DebugTool() = default;

 private:
  void DebugInfoCallback(const planning_msgs::msg::Planning::SharedPtr msg);

  std::string ToColorKeyWord(const float r, const float g, const float b);
  std::string ToLineTypeKeyWord(const uint val);

 private:
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr debug_info_sub_;
  bool flag = false;
  int row_num = 0;
  int col_num = 0;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_H_