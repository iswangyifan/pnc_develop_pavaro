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
#include "control_msgs/proto/Control.pb.h"
#include "geometry_msgs/proto/PoseWithCovarianceStamped.pb.h"
//#include "rclcpp/rclcpp.hpp"
#include "simulator/proto/rviz_2d_overlay_msgs.pb.h"
#include "simulator/debug_tool/matplotlibcpp.h"
#include "control_msgs/proto/ControlDebug.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "visualization_msgs/proto/Marker.pb.h"
#include "visualization_msgs/proto/MarkerArray.pb.h"
#include "pavaro/component/component.h"

namespace deepway {
namespace simulator {
namespace control {
class DebugTool : public apollo::os::computing::Component<> {
 public:
  DebugTool(/*const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("debug_tool", options*/) {
    open_debug_sub_ = _node->CreateSubscriber<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command",
        std::bind(&DebugTool::OpenDebugCallback, this, std::placeholders::_1));

    debug_info_sub_ = _node->CreateSubscriber<control_msgs::msg::Control>(
        "/pnc/control",
        std::bind(&DebugTool::DebugInfoCallback, this, std::placeholders::_1));

    control_debug_info_sub_ = _node->CreateSubscriber<control_msgs::msg::ControlDebug>(
        "/pnc/control_debug",
        std::bind(&DebugTool::ControlDebugInfoCallback, this, std::placeholders::_1));

    control_debug_marker_pub_ = _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/control/predicted_trajectory_topic");
    localization_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            "/localization/output",
            std::bind(&DebugTool::LocalizationCallback, this, std::placeholders::_1));
    // // load yaml param
    //this->declare_parameter<std::string>("gflag_config_file_path", "");
    // this->declare_parameter<std::string>("log_dir", "");
    std::string gflag_config_file_path = _node->config() + "/simulator.conf";
    // std::string log_dir;
    //this->get_parameter("gflag_config_file_path", gflag_config_file_path);
    // this->get_parameter("log_dir", log_dir);

    // // init gflag param
    pnc::File::GetGflagConfig(gflag_config_file_path);
    // FLAGS_log_dir = log_dir;
    // // set log file
    // static std::shared_ptr<pnc::GlogHelper> gh_ptr{
    //     new pnc::GlogHelper{"debug_tool"}};

    control_overlay_pub_ =
        _node->CreatePublisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/control_overlay");

    AINFO << "debug_tool Node Created!";
  }
  ~DebugTool() = default;

 private:
  void OpenDebugCallback(
      const std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped>& msg);

  void DebugInfoCallback(const std::shared_ptr<control_msgs::msg::Control>& msg);

  void ControlDebugInfoCallback(const std::shared_ptr<control_msgs::msg::ControlDebug>& msg);

  void LocalizationCallback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);

  std::string ToColorKeyWord(const float r, const float g, const float b);

  std::string ToLineTypeKeyWord(const uint val);

  void PublishControlDebugInfo();

  void PublishControlOverlayText();

 private:
  std::shared_ptr<apollo::os::computing::Subscriber<geometry_msgs::msg::PoseWithCovarianceStamped>>
      open_debug_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::Control>> debug_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>>
      control_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::ControlDebug>> control_debug_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>> control_debug_marker_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> localization_sub_;

  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ = nullptr;

  bool flag = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;

  double x_ = 0.0;
  double y_ = 0.0;
  double theta_ = 0.0;
  std::unique_ptr<control_msgs::msg::Control> control_command_ = nullptr;
};
}  // namespace control
}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_H_