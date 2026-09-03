/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "chassis_msgs/msg/chassis_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common_msgs/msg/vehicle_signal.hpp"
#include "em_lane.pb.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_em_msgs/msg/em_lanes.hpp"
#include "perception_em_msgs/msg/em_obstacles.hpp"
#include "perception_em_msgs/msg/prediction_obstacles.hpp"
#include "perception_em_msgs/msg/trailer_detection.hpp"
#include "perception_nn_msgs/msg/objects.hpp"
#include "perception_nn_msgs/msg/toll_access.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "routing_msgs/msg/routing_info.hpp"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"
#include "simulator/debug_tool/matplotlibcpp.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "perception_em_msgs/msg/prediction_lead_vehicles.hpp"
#include "platoon_control_msgs/msg/platoon_state.hpp"
#include "planning_msgs/msg/reference_lines.hpp"
#include "control_msgs/msg/control.hpp"
#include "control_msgs/msg/control_debug.hpp"
#include "calibration_msgs/msg/trans_forms.hpp"
#include "perception_em_msgs/msg/prediction_reference_lines.hpp"
#include "perception_em_msgs/msg/prediction_reference_line.hpp"
#include "perception_nn_msgs/msg/lane_lines.hpp"
#include "perception_nn_msgs/msg/lane_line.hpp"
#include "perception_nn_msgs/msg/split_line3_f.hpp"
#include "perception_nn_msgs/msg/point_xyz.hpp"
#include "perception_nn_msgs/msg/lane_line_type.hpp"

//safety
#include "safety_msgs/msg/safety_output.hpp"



namespace deepway {
namespace simulator {
namespace planning {
class DebugTool : public rclcpp::Node {
 public:
  struct Statistics {
    double left_position_error = 0.0;
    double right_position_error = 0.0;
    double position_error = 0.0;
    double mean_position_error = 0.0;

    double speed_error = 0.0;
    double mean_speed_error = 0.0;
  };

  struct PoseInfo {
    double x;
    double y;
    double theta;
    double s;

    PoseInfo() = default;

    PoseInfo(const double _x, const double _y, 
             const double _theta, const double _s)
        : x(_x)
        , y(_y)
        , theta(_theta)
        , s(_s) {}
  };

  struct SpeedInfo {
    double timestamp;
    double speed;
    double acc;

    SpeedInfo() = default;

    SpeedInfo(const double time, const double _speed, const double _acc)
        : timestamp(time)
        , speed(_speed)
        , acc(_acc) {}
  };

 public:
  DebugTool(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("debug_tool", options) {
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

    control_info_sub_ = this->create_subscription<control_msgs::msg::Control>(
        "/pnc/control", 10,
        std::bind(&DebugTool::ControlInfoCallback, this, std::placeholders::_1));

    control_debug_info_sub_ = this->create_subscription<control_msgs::msg::ControlDebug>(
        "/pnc/control_debug", 10,
        std::bind(&DebugTool::ControlDebugInfoCallback, this, std::placeholders::_1));

    control_debug_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/control/predicted_trajectory_topic", 10);
    
    control_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/control_overlay", 1);

    ref_lines_sub_ =
        this->create_subscription<planning_msgs::msg::ReferenceLines>(
            "/pnc/ref_lines", 10,
            std::bind(&DebugTool::ReferenceLinesCallback, this,
                      std::placeholders::_1));

    origin_ref_lines_sub_ =
        this->create_subscription<planning_msgs::msg::ReferenceLines>(
            "/origin/pnc/ref_lines", 10,
            std::bind(&DebugTool::OriginReferenceLinesCallback, this,
                      std::placeholders::_1));

    origin_planning_traj_sub_ =
        this->create_subscription<planning_msgs::msg::Planning>(
            "/origin/pnc/planning", 10,
            std::bind(&DebugTool::OriginPlanningTrajCallback, this,
                      std::placeholders::_1));

    localization_sub_ =
        this->create_subscription<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", 1,
            std::bind(&DebugTool::LocalizationCallback, this,
                      std::placeholders::_1));

    trailer_sub_ =
        this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
            "/perception/em/inner/lidar_trailer_detection", 1,
            std::bind(&DebugTool::TrailerDetectionCallback, this,
                      std::placeholders::_1));

    traffic_lights_sub_ =
        this->create_subscription<perception_nn_msgs::msg::Objects>(
            "/perception/nn/tlr", 1,
            std::bind(&DebugTool::TrafficLightsCallback, this,
                      std::placeholders::_1));

    toll_access_sub_ =
        this->create_subscription<perception_nn_msgs::msg::TollAccess>(
            "/perception/nn/tan", 1,
            std::bind(&DebugTool::TollAccessCallback, this,
                      std::placeholders::_1));

    em_lanes_sub_ = this->create_subscription<perception_em_msgs::msg::EmLanes>(
        "/perception/em/lanes", 1,
        std::bind(&DebugTool::EmlanesCallback, this, std::placeholders::_1));

    vld_sub_ = this->create_subscription<perception_nn_msgs::msg::LaneLines>(
        "/perception/nn/vld", 1,
         std::bind(&DebugTool::VldCallback, this, std::placeholders::_1));

    vehicle_body_sub_ =
        this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
            "/data_interface/chassis/vehicle_body", 1,
            std::bind(&DebugTool::VehicleBodyCallback, this,
                      std::placeholders::_1));

    chassis_info_sub_ = this->create_subscription<chassis_msgs::msg::ChassisInfo>(
        "/data_interface/chassis/chassis_info", 1,
        std::bind(&DebugTool::ChassisInfoCallback, this, std::placeholders::_1));

    em_obstacles_sub_ =
        this->create_subscription<perception_em_msgs::msg::EmObstacles>(
            "/perception/em/obstacles", 1,
            std::bind(&DebugTool::EmObstaclesCallback, this,
                      std::placeholders::_1));

    prediction_obstacles_sub_ =
        this->create_subscription<perception_em_msgs::msg::PredictionObstacles>(
            "/perception/em/prediction", 1,
            std::bind(&DebugTool::PredictionObstaclesCallback, this,
                      std::placeholders::_1));

    prediction_lead_vehicle_sub_ =
        this->create_subscription<perception_em_msgs::msg::PredictionLeadVehicles>(
            "/perception/em/predictionleadervehicle", 1,
            std::bind(&DebugTool::PredictionLeadVehicleCallback, this,
                      std::placeholders::_1));

    //safety
    occ_info_sub_ = this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
        "/perception/em/occ_points", 10,
        std::bind(&DebugTool::OccInfoCallback, this, std::placeholders::_1));

    // prls
    prls_sub_ = this->create_subscription<
        perception_em_msgs::msg::PredictionReferenceLines>(
        "/prediction/ref_lines", 10,
        std::bind(&DebugTool::PRLsCallback, this, std::placeholders::_1));

    pub_prediction_debug_marker_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/prediction/debug_marker", 10);
    // prls

    routing_sub_ = this->create_subscription<routing_msgs::msg::RoutingInfo>(
        "/map/routing", 1,
        std::bind(&DebugTool::RoutingCallback, this, std::placeholders::_1));

    psm_sub_ = this->create_subscription<platoon_control_msgs::msg::PlatoonState>(
        "/psc/state_output", 1,
        std::bind(&DebugTool::PsmStateCallback, this, std::placeholders::_1));

    v2v_lead_loc_sub_ = this->create_subscription<localization_msgs::msg::LocalizeOutput>(
        "/v2v/localization/output", 1,
        std::bind(&DebugTool::LeadVehLocCallback, this, std::placeholders::_1));

    sensorparam_sub_ = this->create_subscription<calibration_msgs::msg::TransForms>(
        "/sensorparam", 1,
        std::bind(&DebugTool::SensorparamCallback, this, std::placeholders::_1));

    //safety
    safety_control_info_sub_ = this->create_subscription<safety_msgs::msg::SafetyOutput>(
        "/pnc/safety_control", 10,
        std::bind(&DebugTool::SafetyControlInfoCallback, this, std::placeholders::_1));
    safety_monitor_info_sub_ = this->create_subscription<safety_msgs::msg::SafetyOutput>(
        "/pnc/safety_monitor", 10,
        std::bind(&DebugTool::SafetyMonitorInfoCallback, this, std::placeholders::_1));
    safety_control_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/safety_control_overlay", 1);
    safety_monitor_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/safety_monitor_overlay", 1);

    ego_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/ego_model", 1);

    ego_planning_loop_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/ego_planning_loop_model", 1);

    lead_vehicle_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/lead_vehicle_model", 1);
    
    pub_debug_marker_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          "/pnc/debug_marker", 10);

    pub_origin_debug_marker_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          "/origin/pnc/debug_marker", 10);

    pub_track_marker_ = 
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          "/pnc/track_marker", 10);

    planning_debug_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/planning_debug", 1);

    origin_planning_debug_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/origin_planning_debug", 1);

    em_lanes_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/em_lanes", 1);

    vld_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/vld", 1);

    planning_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/planning_overlay", 1);

    chassis_overlay_pub_ =
        this->create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
            "/debug_tool/chassis_overlay", 1);

    em_object_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/perception/viz/object", 1);

    pred_traj_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/prediction/viz/traj", 1);

    routing_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::Marker>(
            "/debug_tool/viz/routing", 1);

    occ_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/occ_detection", 10);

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

    // tf
    tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    AINFO << "debug_tool Node Created!";
  }

  ~DebugTool() = default;

 private:
  void InitParam();

  void SimCmdCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  void PlanningTrajCallback(const planning_msgs::msg::Planning::SharedPtr msg);

  void OriginPlanningTrajCallback(
      const planning_msgs::msg::Planning::SharedPtr msg);

  void LocalizationCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  void TrailerDetectionCallback(
      const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);

  void TrafficLightsCallback(
      const perception_nn_msgs::msg::Objects::SharedPtr msg);

  void TollAccessCallback(
      const perception_nn_msgs::msg::TollAccess::SharedPtr msg);

  void EmlanesCallback(const perception_em_msgs::msg::EmLanes::SharedPtr msg);

  void VldCallback(const perception_nn_msgs::msg::LaneLines::SharedPtr msg);

  void VehicleBodyCallback(
      const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg);

  void ChassisInfoCallback(const chassis_msgs::msg::ChassisInfo::SharedPtr msg);

  void EmObstaclesCallback(
      const perception_em_msgs::msg::EmObstacles::SharedPtr msg);

  void PredictionObstaclesCallback(
      const perception_em_msgs::msg::PredictionObstacles::SharedPtr msg);

  void PredictionLeadVehicleCallback(
      const perception_em_msgs::msg::PredictionLeadVehicles::SharedPtr msg);

  void RoutingCallback(const routing_msgs::msg::RoutingInfo msg);

  void PsmStateCallback(
      const platoon_control_msgs::msg::PlatoonState::SharedPtr msg);

  void LeadVehLocCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  void ReferenceLinesCallback(
      const planning_msgs::msg::ReferenceLines::SharedPtr msg);

  void OriginReferenceLinesCallback(
      const planning_msgs::msg::ReferenceLines::SharedPtr msg);

  void SensorparamCallback(
      const calibration_msgs::msg::TransForms::SharedPtr msg);

  std::string ToColorKeyWord(const float r, const float g, const float b);

  std::string ToLineTypeKeyWord(const uint val);

  void PublishPlanningDebugInfo();

  void PublishPlanningOverlayText();

  void PublishChassisOverlayText();

  void MarkerTimerCallback();

  void GenerateChart();

  void PublishClock();

  void PublishTF();

  void PublishRouting();

  void ShowLaneID(const double& s_step, const std::string& lane_id,
                  const std::string& lane_order,
                  const std::vector<deepway::pnc::Vec2d>& center_pts,
                  visualization_msgs::msg::MarkerArray* const marker_array);

  void CalculateOverlapPoints(
    const planning_msgs::msg::ReferenceLine& reference_line,
    visualization_msgs::msg::MarkerArray* const marker_array);

  // prls
  void CalculateOverlapPoints(
      const perception_em_msgs::msg::PredictionReferenceLine& reference_line,
      visualization_msgs::msg::MarkerArray* const marker_array);

  void PRLsCallback(
      const perception_em_msgs::msg::PredictionReferenceLines::SharedPtr msg);
  // prls

  void HandlePoseHistory();

  void HandleSpeedHistory();

  void DataStatistics();

  PoseInfo FindMatchPoint();

  void PublishTrackMarker();

  void ControlInfoCallback(const control_msgs::msg::Control::SharedPtr msg);

  void ControlDebugInfoCallback(const control_msgs::msg::ControlDebug::SharedPtr msg);

  void PublishControlOverlayText();

  std::string HandleSensorParamsTopic();

  void ClearTimeOutTopicShow();

  void UpdateDynamicModelWithPerfectControl();
  // safety
  void SafetyControlInfoCallback(const safety_msgs::msg::SafetyOutput::SharedPtr msg);
  void SafetyMonitorInfoCallback(const safety_msgs::msg::SafetyOutput::SharedPtr msg);
  void PublishSafetyControlOverlayText();
  void PublishSafetyMonitorOverlayText();
  void OccInfoCallback(const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);
  void PublishOccPointClouds();

 private:
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      open_debug_sub_;
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      planning_traj_sub_,
      origin_planning_traj_sub_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr
      trailer_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::EmLanes>::SharedPtr
      em_lanes_sub_;
  rclcpp::Subscription<perception_nn_msgs::msg::LaneLines>::SharedPtr
      vld_sub_;
  rclcpp::Subscription<perception_nn_msgs::msg::Objects>::SharedPtr
      traffic_lights_sub_;
  rclcpp::Subscription<perception_nn_msgs::msg::TollAccess>::SharedPtr
      toll_access_sub_;
  rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      vehicle_body_sub_;
  rclcpp::Subscription<chassis_msgs::msg::ChassisInfo>::SharedPtr
      chassis_info_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::EmObstacles>::SharedPtr
      em_obstacles_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::PredictionObstacles>::SharedPtr
      prediction_obstacles_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::PredictionLeadVehicles>::SharedPtr
  prediction_lead_vehicle_sub_;
  rclcpp::Subscription<platoon_control_msgs::msg::PlatoonState>::SharedPtr psm_sub_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr v2v_lead_loc_sub_;

  rclcpp::Subscription<routing_msgs::msg::RoutingInfo>::SharedPtr routing_sub_;
  rclcpp::Subscription<planning_msgs::msg::ReferenceLines>::SharedPtr ref_lines_sub_;
  rclcpp::Subscription<planning_msgs::msg::ReferenceLines>::SharedPtr origin_ref_lines_sub_;

  rclcpp::Subscription<calibration_msgs::msg::TransForms>::SharedPtr sensorparam_sub_;
  rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr occ_info_sub_;

   // prls
  rclcpp::Subscription<
      perception_em_msgs::msg::PredictionReferenceLines>::SharedPtr prls_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      pub_prediction_debug_marker_;
  // prls

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      ego_marker_pub_, lead_vehicle_marker_pub_, ego_planning_loop_marker_pub_,
      planning_debug_marker_pub_, origin_planning_debug_marker_pub_,
      em_lanes_marker_pub_, vld_marker_pub_, em_object_marker_pub_, pred_traj_marker_pub_,
      traffic_lights_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      routing_marker_pub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      planning_overlay_pub_,
      chassis_overlay_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      pub_debug_marker_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      pub_origin_debug_marker_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      pub_track_marker_;

  rclcpp::Subscription<control_msgs::msg::Control>::SharedPtr control_info_sub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      control_overlay_pub_;
  rclcpp::Subscription<control_msgs::msg::ControlDebug>::SharedPtr control_debug_info_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr control_debug_marker_pub_;

  rclcpp::Subscription<safety_msgs::msg::SafetyOutput>::SharedPtr safety_control_info_sub_;
  rclcpp::Subscription<safety_msgs::msg::SafetyOutput>::SharedPtr safety_monitor_info_sub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      safety_control_overlay_pub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr
      safety_monitor_overlay_pub_;

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr occ_marker_pub_;


  std::unique_ptr<control_msgs::msg::Control> control_command_ = nullptr;
  std::unique_ptr<safety_msgs::msg::SafetyOutput> safety_command_ = nullptr;
  std::unique_ptr<safety_msgs::msg::SafetyOutput> safety_monitor_ = nullptr;
  std::unique_ptr<perception_em_msgs::msg::TrailerDetection> occ_detection_ = nullptr;

  bool figure_has_opened = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;

  std::unique_ptr<planning_msgs::msg::Planning> planning_traj_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ =
      nullptr;
  std::unique_ptr<calibration_msgs::msg::TransForms> sensorparam_ = nullptr;
  bool is_trailer_ = false;
  double trailer_angle_ = 0.0;
  double trailer_rec_time_ = 0.0;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  bool publish_clock_ = false;
  double sim_rate_ = 1.0;
  bool use_vld_ = false;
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

  double x_1_ = 0.0;
  double y_1_ = 0.0;
  double theta_1_ = 0.0;
  double v_1_ = 0.0;
  double a_1_ = 0.0;
  double roll_ = 0.0;
  double yawrate_ = 0.0;

  double x_1_plannning_loop_ = 0.0;
  double y_1_plannning_loop_ = 0.0;
  double theta_1_plannning_loop_ = 0.0;
  int prev_point_index_ = 0;
  int next_point_index_ = 0;
  common_msgs::msg::TrajectoryPoint prev_point_;
  common_msgs::msg::TrajectoryPoint next_point_;

  int prediction_error_code_ = 0;

  int em_lane_quality_ = 0;
  std::string em_lane_source_;

  std::unique_ptr<chassis_msgs::msg::VehicleBodyInfo> vehicle_body_ = nullptr;
  std::unique_ptr<chassis_msgs::msg::ChassisInfo> chassis_info_ = nullptr;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;

  std::unique_ptr<perception_em_msgs::msg::PredictionLeadVehicles> pre_lead_vehicle_ = nullptr;
  std::unique_ptr<perception_em_msgs::msg::PredictionLeadVehicle> lead_vehicle_ = nullptr;
  std::unique_ptr<platoon_control_msgs::msg::PlatoonState> psm_state_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> v2v_lead_veh_loc_ = nullptr;

  std::unique_ptr<perception_nn_msgs::msg::TollAccess> toll_access_ = nullptr;

  std::tuple<double, double, int> routing_info_;

  double max_speed_limit_ = 120.0;

  enum Color {
    RED = 0,
    GREEN = 1,
    YELLOW,
  };
  std::unordered_map<std::string, Color>
      traffic_lights_map_;  // <lane_ids, color>

  bool is_lead_vailed_;
  bool is_ego_vailed_;
  bool find_lead_vehicle_;
  std::vector<PoseInfo> lv_pose_his_;
  std::vector<PoseInfo> ego_pose_his_;
  std::vector<SpeedInfo> lv_speed_his_;
  std::vector<SpeedInfo> ego_speed_his_;
  Statistics all_statistics_;
  Statistics current_statistics_;
  uint64_t speed_sequence_num_ = 0;
  uint64_t position_sequence_num_ = 0;
  double ego_local_loc_x_ = 0.0;
  double ego_local_loc_y_ = 0.0;
  double ego_local_loc_theta_ = 0.0;

  double trajectory_time_used_by_control_ = 0.0;

  double last_planning_timestamp_ = 0.0;
  double last_reference_lines_timestamp_ = 0.0;
  double last_em_obstalces_timestamp_ = 0.0;
  double last_em_lanes_timestamp_ = 0.0;
  double last_prediction_timestamp_ = 0.0;
  double last_traffic_lights_timestamp_ = 0.0;
  double last_toll_access_timestamp_ = 0.0;
  double last_lead_vehicle_tiemstamp_ = 0.0;
  double last_localization_timestamp_ =0.0;
  double last_control_timestamp_ =0.0;

  bool use_rviz_sh_ = false;
};

inline std::string ToObsTypeString(int val) {
  switch (val) {
    case 0:
      return "UNKNOWN";
    case 1:
      return "VEHICLE";
    case 2:
      return "BICYCLE";
    case 3:
      return "BARRIER";
    case 4:
      return "SIGN";
    case 5:
      return "PEDESTRIAN";
    case 6:
      return "ANIMAL";
    case 7:
      return "GROUND";
    case 8:
      return "CURB";
    case 9:
      return "VEGETATION";
    case 10:
      return "TERRAIN";
    case 11:
      return "GATE";
    case 12:
      return "GENERAL_STATIC_OBSTACLE";
    case 13:
      return "BUILDING";
    case 14:
      return "POTHOLE";
    case 15:
      return "SPEED_BUMP";
    case 16:
      return "POLE";
    case 17:
      return "UNKNOWN_MOVABLE";
    case 18:
      return "UNKNOWN_UNMOVABLE";
    case 19:
      return "RESERVE1";
    case 20:
      return "RESERVE2";
    case 21:
      return "RESERVE3";
    case 22:
      return "RESERVE4";
    case 23:
      return "MAX_OBJECT_TYPE";
    default:
      return "UNKNOWN";
  }
};

inline std::string ToObsSubTypeString(int val) {
  switch (val) {
    case 0:
      return "ST_UNKNOWN";
    case 1:
      return "ST_CAR";
    case 2:
      return "ST_LIGHT_TRUCK";
    case 3:
      return "ST_TOW_TRUCK";
    case 4:
      return "ST_TRAILER";
    case 5:
      return "ST_FREIGHT_HAULER";
    case 6:
      return "ST_ENGINEERING_TRUCK";
    case 7:
      return "ST_BUS";
    case 8:
      return "ST_FIRE_ENGINE";
    case 9:
      return "ST_MOTORCYCLE";
    case 10:
      return "ST_TRICYCLE";
    case 11:
      return "ST_TRAFFIC_CONE";
    case 12:
      return "ST_WATER_BARRIER";
    case 13:
      return "ST_CRASH_BARREL";
    case 14:
      return "ST_STONE_BOLLARD";
    case 15:
      return "ST_LANE_DIVIDER_POST";
    case 16:
      return "ST_OTHER_CONE";
    case 17:
      return "ST_SIGN";
    case 18:
      return "ST_WARNING_TRIANGLE";
    case 19:
      return "ST_PEDESTRIAN";
    case 20:
      return "ST_CART";
    case 21:
      return "ST_LARGE_ANIMAL";
    case 22:
      return "ST_SMALL_ANIMAL";
    case 23:
      return "ST_NONSTANDARD_VEHICLE";
    case 24:
      return "ST_GROUND";
    case 25:
      return "ST_CURB";
    case 26:
      return "ST_VEGETATION";
    case 27:
      return "ST_TERRAIN";
    case 28:
      return "ST_BARRIER";
    case 29:
      return "ST_GATE";
    case 30:
      return "ST_GENERAL_STATIC_OBSTACLE";
    case 31:
      return "ST_BUILDING";
    case 32:
      return "ST_POTHOLE";
    case 33:
      return "ST_SPEED_BUMP";
    case 34:
      return "ST_POLE";
    case 35:
      return "ST_RESERVE1";
    case 36:
      return "ST_RESERVE2";
    case 37:
      return "ST_RESERVE3";
    case 38:
      return "ST_RESERVE4";
    case 39:
      return "ST_RESERVE5";
    case 40:
      return "ST_RESERVE6";
    case 41:
      return "ST_RESERVE7";
    case 42:
      return "ST_RESERVE8";
    case 43:
      return "ST_RESERVE9";
    case 44:
      return "ST_RESERVE10";
    case 45:
      return "ST_MAX_OBJECT_TYPE";
    default:
      return "ST_UNKNOWN";
  }
};

inline std::string ToPredictionManeuverTypeString(int val) {
  switch (val) {
    case 0:
      return "UNKNOWN";
    case 1:
      return "STATIONARY";
    case 2:
      return "MOVING";
    case 3:
      return "LEFT_CHANGE";
    case 4:
      return "STRAIGHT";
    case 5:
      return "RIGHT_CHANGE";
    default:
      return "UNKNOWN";
  }
}

}  // namespace planning
}  // namespace simulator
}  // namespace deepway
#endif  // SIMULATOR_DEBUG_TOOL_H_