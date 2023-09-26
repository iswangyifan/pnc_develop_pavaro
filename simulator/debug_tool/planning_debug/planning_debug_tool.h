/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common_msgs/msg/vehicle_signal.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_em_msgs/msg/em_lanes.hpp"
#include "perception_em_msgs/msg/em_obstacles.hpp"
#include "perception_em_msgs/msg/trailer_detection.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"
#include "simulator/debug_tool/matplotlibcpp.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace plt = matplotlibcpp;

namespace deepway {
namespace simulator {

class DebugTool : public rclcpp::Node {
 public:
  DebugTool() : Node("debug_tool") {
    InitParam();
    open_debug_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 1,
        std::bind(&DebugTool::SimCmdCallback, this, std::placeholders::_1));

    planning_traj_sub_ =
        this->create_subscription<planning_msgs::msg::Planning>(
            "/pnc/planning", 10,
            std::bind(&DebugTool::PlanningTrajCallback, this,
                      std::placeholders::_1));

    localization_sub_ =
        this->create_subscription<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", 1,
            std::bind(&DebugTool::LocalizationCallback, this,
                      std::placeholders::_1));

    trailer_sub_ =
        this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
            "/perception/em/trailer_angle", 1,
            std::bind(&DebugTool::TrailerDetectionCallback, this,
                      std::placeholders::_1));

    em_lanes_sub_ = this->create_subscription<perception_em_msgs::msg::EmLanes>(
        "/perception/em/lanes", 1,
        std::bind(&DebugTool::EmlanesCallback, this, std::placeholders::_1));

    vehicle_body_sub_ =
        this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
            "/data_interface/chassis/vehicle_body", 1,
            std::bind(&DebugTool::VehicleBodyCallback, this,
                      std::placeholders::_1));

    em_obstacles_sub_ =
        this->create_subscription<perception_em_msgs::msg::EmObstacles>(
            "/perception/em/obstacles", 1,
            std::bind(&DebugTool::EmObstaclesCallback, this,
                      std::placeholders::_1));

    ego_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/ego_model", 1);

    em_lanes_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/em_lanes", 1);

    planning_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/planning_overlay", 1);

    chassis_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/chassis_overlay", 1);

    em_object_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/perception/viz/object", 1);

    clock_pub_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 1);

    marker_timer_ = rclcpp::create_timer(
        this, this->get_clock(), std::chrono::milliseconds(20),
        std::bind(&DebugTool::MarkerTimerCallback, this));

    std::thread chart_thread(std::bind(&DebugTool::GenerateChart, this));
    chart_thread.detach();

    if (publish_clock_) {
      real_time_ = this->get_clock()->now();
      msg_.clock = real_time_;
      std::thread clock_thread(&DebugTool::PublishClock, this);
      clock_thread.detach();
    }

    AINFO << "debug_tool Node Created!";
  }
  ~DebugTool() = default;

 private:
  void InitParam();
  void SimCmdCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  void PlanningTrajCallback(const planning_msgs::msg::Planning::SharedPtr msg);

  void LocalizationCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  void TrailerDetectionCallback(
      const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);

  void EmlanesCallback(const perception_em_msgs::msg::EmLanes::SharedPtr msg);

  void VehicleBodyCallback(
      const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg);

  void EmObstaclesCallback(
      const perception_em_msgs::msg::EmObstacles::SharedPtr msg);

  std::string ToColorKeyWord(const float r, const float g, const float b);
  std::string ToLineTypeKeyWord(const uint val);
  void PublishOverlayText();
  void MarkerTimerCallback();
  void GenerateChart();
  void PublishClock();

 private:
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      open_debug_sub_;
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      planning_traj_sub_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr
      trailer_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::EmLanes>::SharedPtr
      em_lanes_sub_;
  rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      vehicle_body_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::EmObstacles>::SharedPtr
      em_obstacles_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      ego_marker_pub_,
      em_lanes_marker_pub_, em_object_marker_pub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      planning_overlay_pub_,
      chassis_overlay_pub_;
  bool figure_has_opened = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;

  std::unique_ptr<planning_msgs::msg::Planning> planning_traj_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ =
      nullptr;
  bool is_trailer_ = false;
  double trailer_angle_ = 0.0;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  bool publish_clock_ = false;
  double sim_rate_ = 1.0;
  rclcpp::Time real_time_;
  rosgraph_msgs::msg::Clock msg_;

  std::string control_mode_;
  double tractor_rear_to_back_;
  double tractor_length_;
  double tractor_width_;
  double tractor_height_;
  double trailer_rear_to_back_;
  double trailer_length_;
  double trailer_width_;
  double trailer_height_;
  double tractor_rear_axle_to_hitch_;
  double trailer_wheel_base_;

  std::unique_ptr<chassis_msgs::msg::VehicleBodyInfo> vehicle_body_ = nullptr;
  bool publish_obj_marker_ = false;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_H_