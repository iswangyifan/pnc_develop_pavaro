/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
// #include <unordered_map>
#include <vector>

#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
// #include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "control_msgs/msg/control.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"
#include "simulator/debug_tool/matplotlibcpp.h"
#include "control_msgs/msg/control_debug.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {
namespace control {
class DebugTool : public rclcpp::Node {
 public:
  DebugTool(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("debug_tool", options) {
    open_debug_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 10,
        std::bind(&DebugTool::OpenDebugCallback, this, std::placeholders::_1));

    debug_info_sub_ = this->create_subscription<control_msgs::msg::Control>(
        "/pnc/control", 10,
        std::bind(&DebugTool::DebugInfoCallback, this, std::placeholders::_1));

    control_debug_info_sub_ = this->create_subscription<control_msgs::msg::ControlDebug>(
        "/pnc/control_debug", 10,
        std::bind(&DebugTool::ControlDebugInfoCallback, this, std::placeholders::_1));

    control_debug_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/control/predicted_trajectory_topic", 10);
    localization_sub_ =
        this->create_subscription<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", 10,
            std::bind(&DebugTool::LocalizationCallback, this, std::placeholders::_1));
    // // load yaml param
    this->declare_parameter<std::string>("gflag_config_file_path", "");
    // this->declare_parameter<std::string>("log_dir", "");
    std::string gflag_config_file_path;
    // std::string log_dir;
    this->get_parameter("gflag_config_file_path", gflag_config_file_path);
    // this->get_parameter("log_dir", log_dir);

    // // init gflag param
    pnc::File::GetGflagConfig(gflag_config_file_path);
    // FLAGS_log_dir = log_dir;
    // // set log file
    // static std::shared_ptr<pnc::GlogHelper> gh_ptr{
    //     new pnc::GlogHelper{"debug_tool"}};

    control_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/control_overlay", 1);

    AINFO << "debug_tool Node Created!";
  }
  ~DebugTool() = default;

 private:
  void OpenDebugCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  void DebugInfoCallback(const control_msgs::msg::Control::SharedPtr msg);

  void ControlDebugInfoCallback(const control_msgs::msg::ControlDebug::SharedPtr msg);

  void LocalizationCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  std::string ToColorKeyWord(const float r, const float g, const float b);

  std::string ToLineTypeKeyWord(const uint val);

  void PublishControlDebugInfo();

  void PublishControlOverlayText();

 private:
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      open_debug_sub_;
  rclcpp::Subscription<control_msgs::msg::Control>::SharedPtr debug_info_sub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      control_overlay_pub_;
  rclcpp::Subscription<control_msgs::msg::ControlDebug>::SharedPtr control_debug_info_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr control_debug_marker_pub_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr localization_sub_;

  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ = nullptr;

  bool flag = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;

  double x_ = 0.0;
  double y_ = 0.0;
  double theta_ = 0.0;
  double roll_ = 0.0;
  std::unique_ptr<control_msgs::msg::Control> control_command_ = nullptr;
};
}  // namespace control
}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_H_