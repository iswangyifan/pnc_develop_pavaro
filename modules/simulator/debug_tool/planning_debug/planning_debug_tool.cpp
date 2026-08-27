
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning_debug_tool.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Core> 
#include "planning/common/alarm.h"
#include "simulator/common/color_bar.h"
#include "simulator/common/line_marker/line_marker.h"
#include "std_msgs/proto/ColorRGBA.pb.h"
#include "common/gflags/global_gflags.h"
#include "common_msgs/proto/VehicleSignal.pb.h"
#include "pavaro/executor/timer.h"
#include "pavaro/lib/module_loader.h"
#include "simulator_config.pb.h"
#include "common/util/coordinate.h"
#include "localization_pose.pb.h"
#include "common/math/linear_interpolation.h"
#include "pavaro/mlog/log.h"

namespace deepway {
namespace simulator {

namespace planning {
namespace plt = matplotlibcpp;

namespace {
constexpr char kPathBoundCartesianChartTitle[] = "x-y";
constexpr char kPathBoundCenterLineLabel[] = "center line";
constexpr char kPathBoundLaneLowerLabel[] = "lane bound";
constexpr char kPathBoundObstacleLowerLabel[] = "obstacle bound";
constexpr int kMaxPathBoundVisualizationPointCount = 50;
constexpr double kPathBoundLaneLineWidth = 0.2;
constexpr double kPathBoundObstacleLineWidth = 0.35;
constexpr double kPathBoundReferenceAnchorDiameter = 0.18;
constexpr double kPathBoundLaneHeight = 0.15;
constexpr double kPathBoundObstacleHeight = 0.10;
constexpr double kPathBoundReferenceAnchorHeight = 0.25;
constexpr double kPathBoundTimestampRollbackTolerance = 1e-3;

  inline builtin_interfaces::msg::Time get_stamp() {
    uint64_t stamp = apollo::os::computing::time::NowUs();
    int64_t nanoseconds = (static_cast<int64_t>(stamp * 1000ull));  // Convert from us to ns
      builtin_interfaces::msg::Time msg_time;
      constexpr int64_t kRemainder = 1000LL * 1000LL * 1000LL;
      const auto result = std::div(nanoseconds, kRemainder);
      if (result.rem >= 0) {
        msg_time.set_sec(static_cast<std::int32_t>(result.quot));
        msg_time.set_nanosec(static_cast<std::uint32_t>(result.rem));
      } else {
        msg_time.set_sec(static_cast<std::int32_t>(result.quot - 1));
        msg_time.set_nanosec(static_cast<std::uint32_t>(kRemainder + result.rem));
      }
      return msg_time;
  }
}
bool DebugTool::Init(const std::string& mode) {
    InitParam();
      // tf
    tf_br_ = std::make_unique<TransformBroadcaster>(_node);
    open_debug_sub_ = _node->CreateSubscriber<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command",
        std::bind(&DebugTool::SimCmdCallback, this, std::placeholders::_1));
    ego_planning_loop_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/ego_planning_loop_model");
    control_overlay_pub_ =
        _node->CreatePublisher<rviz_overlay_msgs::msg::OverlayText>(
            "/debug_tool/control_overlay");
    control_debug_marker_pub_ = _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/control/predicted_trajectory_topic");
    ego_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/ego_model");
    occ_marker_pub_ = _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
        "/pnc/occ_detection");
    lead_vehicle_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/lead_vehicle_model");
    
    pub_debug_marker_ =
      _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
          "/pnc/debug_marker");

    pub_origin_debug_marker_ =
      _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
          "/origin/pnc/debug_marker");

    pub_track_marker_ = 
      _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
          "/pnc/track_marker");

    planning_debug_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/planning_debug");

    path_bound_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/path_bound");

    origin_planning_debug_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/origin_planning_debug");

    em_lanes_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/em_lanes");

    planning_overlay_pub_ =
        _node->CreatePublisher<rviz_overlay_msgs::msg::OverlayText>(
            "/debug_tool/planning_overlay");

    chassis_overlay_pub_ =
        _node->CreatePublisher<rviz_overlay_msgs::msg::OverlayText>(
            "/debug_tool/chassis_overlay");

    em_object_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/perception/viz/object");

    pred_traj_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/prediction/viz/traj");

    routing_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::Marker>(
            "/debug_tool/viz/routing");

    occ_marker_pub_1_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/occ_detection");
    em_inner_radar_object_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/perception/viz/em_inner_radar_object");
    em_inner_lidar_object_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/perception/viz/em_inner_lidar_object");

    nn_lod_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/nn/viz/lod");
    nn_fuod_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/nn/viz/fuod");
    clock_pub_ = _node->CreatePublisher<rosgraph_msgs::msg::Clock>("/clock");

    pub_prediction_debug_marker_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/prediction/debug_marker");
    occ_cluster_maker_pub_ = _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
        "/debug_tool/viz/occ_cluster");

    origin_occ_cluster_maker_pub_ = _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
        "/debug_tool/viz/origin_occ_cluster");
    safety_control_overlay_pub_ =
        _node->CreatePublisher<rviz_overlay_msgs::msg::OverlayText>(
            "/debug_tool/safety_control_overlay");
    safety_monitor_overlay_pub_ =
        _node->CreatePublisher<rviz_overlay_msgs::msg::OverlayText>(
            "/debug_tool/safety_monitor_overlay");
    safety_fusion0_box_marker_pub_ =
        _node->CreatePublisher<visualization_msgs::msg::MarkerArray>(
            "/debug_tool/viz/aes_fusion0_box");
    control_info_sub_ = _node->CreateSubscriber<control_msgs::msg::Control>(
        "/pnc/control",
        std::bind(&DebugTool::ControlInfoCallback, this, std::placeholders::_1));

    control_debug_info_sub_ = _node->CreateSubscriber<control_msgs::msg::ControlDebug>(
        "/pnc/control_debug",
        std::bind(&DebugTool::ControlDebugInfoCallback, this, std::placeholders::_1));

    safety_control_info_sub_ = _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
        "/pnc/safety_control", 
        std::bind(&DebugTool::SafetyControlInfoCallback, this, std::placeholders::_1));
    safety_monitor_info_sub_ = _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
        "/pnc/safety_monitor",
        std::bind(&DebugTool::SafetyMonitorInfoCallback, this, std::placeholders::_1));
    ref_lines_sub_ =
        _node->CreateSubscriber<planning_msgs::msg::ReferenceLines>(
            "/pnc/ref_lines",
            std::bind(&DebugTool::ReferenceLinesCallback, this,
                      std::placeholders::_1));

    origin_ref_lines_sub_ =
        _node->CreateSubscriber<planning_msgs::msg::ReferenceLines>(
            "/origin/pnc/ref_lines",
            std::bind(&DebugTool::OriginReferenceLinesCallback, this,
                      std::placeholders::_1));
    occ_info_sub_ = _node->CreateSubscriber<perception_em_msgs::msg::OccObstacles>(
        "/perception/em/occ_polygons",
        std::bind(&DebugTool::OccInfoCallback, this, std::placeholders::_1));
    origin_planning_traj_sub_ =
        _node->CreateSubscriber<planning_msgs::msg::Planning>(
            "/origin/pnc/planning",
            std::bind(&DebugTool::OriginPlanningTrajCallback, this,
                      std::placeholders::_1));

    localization_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            "/localization/output",
            std::bind(&DebugTool::LocalizationCallback, this,
                      std::placeholders::_1));

    trailer_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            "/perception/em/inner/lidar_trailer_detection",
            std::bind(&DebugTool::TrailerDetectionCallback, this,
                      std::placeholders::_1));

    v2v_trailer_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            "/v2v/perception/em/inner/lidar_trailer_detection",
            std::bind(&DebugTool::V2VTrailerDetectionCallback, this,
                      std::placeholders::_1));

    traffic_lights_sub_ =
        _node->CreateSubscriber<perception_nn_msgs::msg::Objects>(
            "/perception/nn/tlr",
            std::bind(&DebugTool::TrafficLightsCallback, this,
                      std::placeholders::_1));

    em_lanes_sub_ = _node->CreateSubscriber<perception_em_msgs::msg::EmLanes>(
        "/perception/em/lanes",
        std::bind(&DebugTool::EmlanesCallback, this, std::placeholders::_1));

    vehicle_body_sub_ =
        _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
            "/data_interface/chassis/vehicle_body",
            std::bind(&DebugTool::VehicleBodyCallback, this,
                      std::placeholders::_1));

    chassis_info_sub_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
        "/data_interface/chassis/chassis_info",
        std::bind(&DebugTool::ChassisInfoCallback, this, std::placeholders::_1));

    em_obstacles_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::EmObstacles>(
            "/perception/em/obstacles",
            std::bind(&DebugTool::EmObstaclesCallback, this,
                      std::placeholders::_1));

    prediction_obstacles_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::PredictionObstacles>(
            "/perception/em/prediction",
            std::bind(&DebugTool::PredictionObstaclesCallback, this,
                      std::placeholders::_1));

    prediction_lead_vehicle_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::PredictionLeadVehicles>(
            "/perception/em/predictionleadervehicle",
            std::bind(&DebugTool::PredictionLeadVehicleCallback, this,
                      std::placeholders::_1));
/*
    occ_info_sub_1_ = 
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            "/perception/em/occ_points",
            std::bind(&DebugTool::OccInfoCallback, this,
                      std::placeholders::_1));*/
    em_iner_obs_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::SensorFrameMessage>(
            "/perception/em/inner/obstacles",
            std::bind(&DebugTool::EmInnerObstaclesCallback, this,
                      std::placeholders::_1));
    nn_lod_sub_ =
        _node->CreateSubscriber<perception_nn_msgs::msg::Objects>(
            "/perception/nn/lod",
            std::bind(&DebugTool::NNLodCallback, this,
                      std::placeholders::_1));
    nn_fuod_sub_ =
        _node->CreateSubscriber<perception_nn_msgs::msg::Objects>(
            "/perception/nn/fuod",
            std::bind(&DebugTool::NNFuodCallback, this,
                      std::placeholders::_1));
    // prls
    prls_sub_ = _node->CreateSubscriber<
        perception_em_msgs::msg::PredictionReferenceLines>(
        "/prediction/ref_lines",
        std::bind(&DebugTool::PRLsCallback, this, std::placeholders::_1));
    // prls

    routing_sub_ = _node->CreateSubscriber<routing_msgs::msg::RoutingInfo>(
        "/map/routing",
        std::bind(&DebugTool::RoutingCallback, this, std::placeholders::_1));

    psm_sub_ = _node->CreateSubscriber<platoon_control_msgs::msg::PlatoonState>(
        "/psc/state_output",
        std::bind(&DebugTool::PsmStateCallback, this, std::placeholders::_1));

    v2v_lead_loc_sub_ = _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
        "/v2v/localization/output",
        std::bind(&DebugTool::LeadVehLocCallback, this, std::placeholders::_1));
    planning_traj_sub_ =
        _node->CreateSubscriber<planning_msgs::msg::Planning>(
            "/pnc/planning",
            std::bind(&DebugTool::PlanningTrajCallback, this,
                      std::placeholders::_1));
    sensorparam_sub_ = _node->CreateSubscriber<calibration_msgs::msg::TransForms>(
        "/sensorparam",
        std::bind(&DebugTool::SensorparamCallback, this, std::placeholders::_1));

    occ_cluster_sub_ = _node->CreateSubscriber<planning_msgs::msg::OccCluster>(
            "/pnc/occ_cluster",
            std::bind(&DebugTool::OccClusterCallback, this, std::placeholders::_1));
    origin_occ_cluster_sub_ = _node->CreateSubscriber<planning_msgs::msg::OccCluster>(
            "/origin/pnc/occ_cluster",
            std::bind(&DebugTool::OriginOccClusterCallback, this, std::placeholders::_1));

    auto timer_task = ::apollo::os::computing::Timer::Instance()->AddTask(
          [this] {this->MarkerTimerCallback();}, _node, std::chrono::milliseconds(20));
    if (timer_task != nullptr) {
        timer_task->set_name("MarkerTimerCallback");
        // debug_tool_timer_id = timer_task->id();
    }
    std::thread chart_thread(std::bind(&DebugTool::GenerateChart, this));
    chart_thread.detach();

    if (publish_clock_) {
      real_time_ = apollo::os::computing::time::Now();
      msg_ = std::make_shared<rosgraph_msgs::msg::Clock>();
      //msg_.clock = real_time_;

      msg_->mutable_clock()->CopyFrom(get_stamp());
      std::thread clock_thread(&DebugTool::PublishClock, this);
      clock_thread.detach();
    }

    MLOG(DEBUG_TOOL, INFO) << "debug_tool Node Created!";
    return true;
}
void DebugTool::InitParam() {
  // load yaml param
  /*
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("control_mode", "KINEMATICS");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<bool>("publish_clock", false);
  
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("control_mode", control_mode_);
  */
  #if 1
  std::string gflag_config_file_path, truck_config_file;
  std::string config_path = _node->config() + "/simulator/simulator_config.conf";
  ::apollo::os::computing::ModuleLoader module_loader;
  deepway::simulator::SimulatorConfig config;
  bool res = module_loader.ReadConfig(config_path.c_str(), &config);
  if (!res) {
    MLOG(DEBUG_TOOL, ERROR) << "read pnc planning config error." << config_path;
    return;
  }
  FLAGS_use_utm_coordinate = false;
  control_mode_ = config.control_mode();
  if (control_mode_ == "p") {
    control_mode_ = "PERFECT";
  } else if (control_mode_ == "k") {
    control_mode_ = "KINEMATICS";
  } else if (control_mode_ == "t") {
    control_mode_ = "TORQUE";
  } else if (control_mode_ == "r") {
    control_mode_ = "VEHICLE";
  }
  //this->get_parameter("truck_config_file", truck_config_file);
  //this->get_parameter("publish_clock", publish_clock_);
  truck_config_file = _node->config() + config.truck_config_file();
  publish_clock_ = config.publish_clock();
  gflag_config_file_path = _node->config() + config.gflag_config_file_path();
  use_rviz_sh_ = config.use_rviz_sh();
  bool use_sim_time = config.use_sim_time();
  MLOG(DEBUG_TOOL, INFO) << "truck_config_file: " << truck_config_file << ", gflag_config_file_path: "
    << gflag_config_file_path << ", publish_clock_: " << publish_clock_
    << ", control_mode_: " << control_mode_ << ", use_rviz_sh: "
    << use_rviz_sh_ << ", use sim time: " << use_sim_time;
    // init gflag param
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path);
  FLAGS_truck_config_file = truck_config_file;
  FLAGS_use_sim_time = use_sim_time;
  #endif
  // get truck config
  //auto truck_config = deepway::pnc::TruckConfigProvider::GetConfig();
  // tractor_rear_to_back_ = truck_config.tractor_config().back_overhang_length();
  // tractor_length_ = truck_config.tractor_config().length();
  // tractor_width_ = truck_config.tractor_config().width();
  // tractor_height_ = truck_config.tractor_config().height();

  // trailer_rear_to_back_ = truck_config.trailer_config().back_overhang_length();
  // trailer_length_ = truck_config.trailer_config().length();
  // trailer_width_ = truck_config.trailer_config().width();
  // trailer_height_ = truck_config.trailer_config().height();

  // trailer_wheel_base_ = truck_config.trailer_config().wheel_base();
  // tractor_rear_axle_to_hitch_ =
  //     truck_config.tractor_rear_axle_to_hitch();  // d>0 lizhou //d<0 guozhou

  tractor_rear_to_back_ = 1.454;
  tractor_length_ = 7.975;
  tractor_width_ = 2.55;
  tractor_height_ = 3.95;

  front_edge_to_center_ = 3.9875;
  rear_axle_to_center_ = 2.5335;

  trailer_rear_to_back_ = 3.07;
  trailer_length_ = 12.92;
  trailer_width_ = 2.55;
  trailer_height_ = 3.5;

  trailer_wheel_base_ = 9.0;
  tractor_rear_axle_to_hitch_ = 0.3;  // d>0 lizhou //d<0 guozhou
  rviz_use_utm_coordinate = false;
}

void DebugTool::SimCmdCallback(
    const std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped>& msg) {
  if (msg->header().frame_id() == "planning_chart") {
    MLOG(DEBUG_TOOL, DEBUG) << "Receive SimCmd msg: " << msg->header().frame_id() << "  "
           << msg->pose().covariance(0);
    if (msg->pose().covariance(0) > 0) {
      open_debug = true;
    } else {
      open_debug = false;
    }
  } else if (msg->header().frame_id() == "change_sim_rate") {
    MLOG(DEBUG_TOOL, DEBUG) << "Receive SimCmd msg: " << msg->header().frame_id()
           << "  sim_rate:" << msg->pose().covariance(0);
    sim_rate_ = msg->pose().covariance(0);
  } else if (msg->header().frame_id() == "vld") {
    MLOG(DEBUG_TOOL, DEBUG) << "Receive SimCmd msg: " << msg->header().frame_id()
           << "  use_vld:" << msg->pose().covariance(0);
    if (msg->pose().covariance(0) > 0) {
      use_vld_ = true;
    } else {
      use_vld_ = false;
    }
  }
}

void DebugTool::EmInnerObstaclesCallback(
    const std::shared_ptr<perception_em_msgs::msg::SensorFrameMessage>& msg) {
  last_em_obstalces_timestamp_ = msg->common_header().timestamp_sec();
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //marker_array.markers.push_back(clear_marker);
  // 兜底值，否则遇到 front_radar / front_long_lidar 之外的 sensor_id
  // （如 rear_radar、front_wide_camera）会空 vector 越界访问直接崩
  std::vector<double> color_xyz = {0.5, 0.5, 0.5};
  float size_scale = 1.0, color_a = 0.5;
  std::string sensor_souce = "unknwon";
  if ("front_radar" == msg->sensor_id()){
    color_xyz = {1.0, 0.0, 0.0};
    size_scale = 0.0;
    color_a = 1.0;
    sensor_souce = "Radar";
  }else if ("front_long_lidar" == msg->sensor_id()){
    color_xyz = {1.0, 0.0, 1.0};
    size_scale = 1.0;
    color_a = 0.2;
    sensor_souce = "";
  }

  // model
  for (auto const& obstacle : msg->frame().objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_model");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 2).id() + 1);
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::CUBE);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.center().x() - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.center().y() - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(obstacle.center().z());
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.theta());
    marker->mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    marker->mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    marker->mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    marker->mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker->mutable_scale()->set_x(std::max(obstacle.size().x() * size_scale , 0.1 ));  // obstacle.length;
    marker->mutable_scale()->set_y(std::max(obstacle.size().y() * size_scale , 0.1 ));   // obstacle.width;
    marker->mutable_scale()->set_z(std::max(obstacle.size().z() * size_scale , 0.1 ));
    marker->mutable_color()->set_a(color_a);
    marker->mutable_color()->set_r(color_xyz[0]);
    marker->mutable_color()->set_g(color_xyz[1]);
    marker->mutable_color()->set_b(color_xyz[2]);
    //marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (auto const& obstacle : msg->frame().objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_info");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 2).id() + 1);
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_scale()->set_z(0.6);
    marker->mutable_color()->set_r(color_xyz[0]);
    marker->mutable_color()->set_g(color_xyz[1]);
    marker->mutable_color()->set_b(color_xyz[2]);
    marker->mutable_color()->set_a(color_a);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.center().x() - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.center().y() - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(0.0);

    std::stringstream ss;
    ss << std::fixed;
    // if (msg->common_header.version == 99999) {
    //   ss << "t:" << obstacle.tracking_time << " ";
    // }


    ss << sensor_souce << "_id" << marker->id()
     << "_v" << std::hypot(obstacle.velocity().x(), obstacle.velocity().y()) <<
     "\n";
    marker->set_text(ss.str());
    //marker_array.markers.push_back(std::move(marker));
  }

  if ("front_radar" == msg->sensor_id()){
    em_inner_radar_object_marker_pub_->Publish(marker_array);

  }else if ("front_long_lidar" == msg->sensor_id()){
    em_inner_lidar_object_marker_pub_->Publish(marker_array);
  }
}

void DebugTool::NNFuodCallback(
  const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg) {
  last_em_obstalces_timestamp_ = msg->common_header().timestamp_sec();
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //marker_array.markers.push_back(clear_marker);
  MLOG(DEBUG_TOOL, DEBUG) << "-----------NNFuodCallback:" << msg->header().frame_id()
              << "; " << std::to_string(msg->common_header().timestamp_sec())
              << "; obs nums is " << msg->objects_size()
              << "; model_fov is " << msg->common_header().common_frame_id();


  // model
  for (auto const& obstacle : msg->objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_model");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 2).id() + 1);
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::CUBE);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.box3d().center(0) - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.box3d().center(1) - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(obstacle.box3d().center(2));
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.box3d().yaw());
    marker->mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    marker->mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    marker->mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    marker->mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker->mutable_scale()->set_x(obstacle.box3d().dimensions(0));  // obstacle.length;
    marker->mutable_scale()->set_y(obstacle.box3d().dimensions(1));   // obstacle.width;
    marker->mutable_scale()->set_z(obstacle.box3d().dimensions(2));
    marker->mutable_color()->set_a(0.2);
    marker->mutable_color()->set_r(0.5);
    marker->mutable_color()->set_g(0.5);
    marker->mutable_color()->set_b(0.0);
    //marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (auto const& obstacle : msg->objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_info");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id((marker_array->markers(marker_array->markers_size() - 2).id() + 1));
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_scale()->set_z(0.6);
    marker->mutable_color()->set_r(0.5);
    marker->mutable_color()->set_g(0.5);
    marker->mutable_color()->set_b(0.0);
    marker->mutable_color()->set_a(0.2);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.box3d().center(0) - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.box3d().center(1) - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(0.0);

    std::stringstream ss;
    ss << std::fixed;
    // if (msg->common_header.version == 99999) {
    //   ss << "t:" << obstacle.tracking_time << " ";
    // }
    ss << marker->id() << "\n";
    //  << "type:" << ToObsTypeString(obstacle.type)
    //  << " st_type:" << ToObsSubTypeString(obstacle.sub_type) << "\n"
    //  << "x:" << obstacle.position.x << " y:" << obstacle.position.y << "\n"
    //  << "heading:" << obstacle.theta
    //  << " v:" << std::hypot(obstacle.velocity.x, obstacle.velocity.y) <<
    //  "\n";
    marker->set_text(ss.str());

    //marker_array.markers.push_back(std::move(marker));
  }

  nn_fuod_marker_pub_->Publish(marker_array);

}
void DebugTool::NNLodCallback(
    const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg) {
  last_em_obstalces_timestamp_ = msg->common_header().timestamp_sec();
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //marker_array.markers.push_back(clear_marker);
  MLOG(DEBUG_TOOL, DEBUG) << "-----------NNLodCallback:" << msg->header().frame_id()
              << "; " << std::to_string(msg->common_header().timestamp_sec())
              << "; obs nums is " << msg->objects_size()
              << "; model_fov is " << msg->common_header().common_frame_id();


  // model
  for (auto const& obstacle : msg->objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_model");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 2).id() + 1);
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::CUBE);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.box3d().center(0) - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.box3d().center(1) - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(obstacle.box3d().center(2));
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.box3d().yaw());
    marker->mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    marker->mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    marker->mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    marker->mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker->mutable_scale()->set_x(obstacle.box3d().dimensions(0));  // obstacle.length;
    marker->mutable_scale()->set_y(obstacle.box3d().dimensions(1));   // obstacle.width;
    marker->mutable_scale()->set_z(obstacle.box3d().dimensions(2));
    marker->mutable_color()->set_a(0.2);
    marker->mutable_color()->set_r(0.0);
    marker->mutable_color()->set_g(1.0);
    marker->mutable_color()->set_b(1.0);
    //marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (auto const& obstacle : msg->objects()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    if (rviz_use_utm_coordinate) {
      marker->mutable_header()->set_frame_id("local");
    }
    marker->set_ns("object_info");
    if (marker_array->markers_size() == 1) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 2).id() + 1);
    }
    // marker.id = obstacle.id;
    marker->set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_scale()->set_z(0.6);
    marker->mutable_color()->set_r(0.0);
    marker->mutable_color()->set_g(1.0);
    marker->mutable_color()->set_b(1.0);
    marker->mutable_color()->set_a(0.2);
    marker->mutable_pose()->mutable_position()->set_x(obstacle.box3d().center(0) - x_1_);
    marker->mutable_pose()->mutable_position()->set_y(obstacle.box3d().center(1) - y_1_);
    marker->mutable_pose()->mutable_position()->set_z(0.0);

    std::stringstream ss;
    ss << std::fixed;
    // if (msg->common_header.version == 99999) {
    //   ss << "t:" << obstacle.tracking_time << " ";
    // }
    ss << marker->id() << "\n";
    //  << "type:" << ToObsTypeString(obstacle.type)
    //  << " st_type:" << ToObsSubTypeString(obstacle.sub_type) << "\n"
    //  << "x:" << obstacle.position.x << " y:" << obstacle.position.y << "\n"
    //  << "heading:" << obstacle.theta
    //  << " v:" << std::hypot(obstacle.velocity.x, obstacle.velocity.y) <<
    //  "\n";
    marker->set_text(ss.str());

    //marker_array.markers.push_back(std::move(marker));
  }

  nn_lod_marker_pub_->Publish(marker_array);
}

void DebugTool::OccClusterCallback(
    const std::shared_ptr<planning_msgs::msg::OccCluster>& msg) {
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //marker_array.markers.push_back(clear_marker);
  
  int id = 1;
  for (const auto& box : msg->boxes()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    marker->set_ns("occ_box");
    marker->set_id(id++);
    marker->set_type(visualization_msgs::msg::Marker::LINE_LIST);
    marker->set_action(visualization_msgs::msg::Marker::ADD);

    marker->mutable_scale()->set_x(0.08);

    // 橙色
    marker->mutable_color()->set_r(1.0);
    marker->mutable_color()->set_g(0.5);
    marker->mutable_color()->set_b(0.0);
    marker->mutable_color()->set_a(1.0);

    marker->mutable_pose()->mutable_orientation()->set_w(1.0);

    double c = std::cos(box.theta());
    double s = std::sin(box.theta());

    double dx = (box.length() * 0.5);
    double dy = (box.width()  * 0.5);

    std::vector<Eigen::Vector2d> local_pts = {
        { dx,  dy},
        { dx, -dy},
        {-dx, -dy},
        {-dx,  dy}
    };

    std::vector<geometry_msgs::msg::Point> pts;
    for (const auto& p : local_pts) {
      geometry_msgs::msg::Point pt;
      pt.set_x(box.x() + c * p.x() - s * p.y());
      pt.set_y(box.y() + s * p.x() + c * p.y());

      // 防止 z-fighting
      pt.set_z(0.1);
      pts.push_back(pt);
    }

    // 四条边
    auto add_edge =
        [&](int i, int j) {
            marker->add_points()->CopyFrom(pts[i]);
            marker->add_points()->CopyFrom(pts[j]);
        };

    add_edge(0,1);
    add_edge(1,2);
    add_edge(2,3);
    add_edge(3,0);

    //marker_array.markers.push_back(marker);
  }

  for (const auto& line : msg->lines()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    marker->set_ns("occ_line");
    if (marker_array->markers_size() == 0) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }

    marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_scale()->set_x(0.1);
    marker->mutable_scale()->set_y(0.1);
    marker->mutable_scale()->set_z(0.1);
    marker->mutable_color()->set_r(0.5);
    marker->mutable_color()->set_g(1.0);
    marker->mutable_color()->set_b(0.0);
    marker->mutable_color()->set_a(0.3f);

    for (const auto& pt : line.points()) {
      geometry_msgs::msg::Point* point = marker->add_points();
      point->set_x(pt.x());
      point->set_y(pt.y());
      //marker.points.emplace_back(std::move(point));
    }
    //marker_array.markers.push_back(marker);
  }

  occ_cluster_maker_pub_->Publish(marker_array);
}

void DebugTool::OriginOccClusterCallback(
    const std::shared_ptr<planning_msgs::msg::OccCluster>& msg) {
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //marker_array.markers.push_back(clear_marker);
  
  int id = 1;
  for (const auto& box : msg->boxes()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    marker->set_ns("occ_box");
    marker->set_id(id++);

    marker->set_type(visualization_msgs::msg::Marker::LINE_LIST);
    marker->set_action(visualization_msgs::msg::Marker::ADD);

    marker->mutable_scale()->set_x(0.08);

    // 橙色
    marker->mutable_color()->set_r(1.0);
    marker->mutable_color()->set_g(0.5);
    marker->mutable_color()->set_b(0.0);
    marker->mutable_color()->set_a(0.5);

    // marker.pose.orientation.w = 1.0;

    double c = std::cos(box.theta());
    double s = std::sin(box.theta());

    double dx = (box.length() * 0.5);
    double dy = (box.width() * 0.5);

    std::vector<Eigen::Vector2d> local_pts = {
        { dx,  dy},
        { dx, -dy},
        {-dx, -dy},
        {-dx,  dy}
    };

    std::vector<geometry_msgs::msg::Point> pts;
    for (const auto& p : local_pts) {
      geometry_msgs::msg::Point pt;
      pt.set_x(box.x() + c * p.x() - s * p.y());
      pt.set_y(box.y() + s * p.x() + c * p.y());
      // 防止 z-fighting
      pt.set_z(0.1);
      pts.push_back(pt);
    }

    // 四条边
    auto add_edge =
        [&](int i, int j) {
            marker->add_points()->CopyFrom(pts[i]);
            marker->add_points()->CopyFrom(pts[j]);
        };

    add_edge(0,1);
    add_edge(1,2);
    add_edge(2,3);
    add_edge(3,0);

    //marker_array.markers.push_back(marker);
  }

  for (const auto& line : msg->lines()) {
    visualization_msgs::msg::Marker* marker = marker_array->add_markers();
    marker->mutable_header()->set_frame_id("vehicle");
    marker->set_ns("occ_line");
    if (marker_array->markers_size() == 0) {
      marker->set_id(0);
    } else {
      marker->set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }

    marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_scale()->set_x(0.1);
    marker->mutable_scale()->set_y(0.1);
    marker->mutable_scale()->set_z(0.1);
    marker->mutable_color()->set_r(0.5);
    marker->mutable_color()->set_g(1.0);
    marker->mutable_color()->set_b(0.0);
    marker->mutable_color()->set_a(0.3);

    for (const auto& pt : line.points()) {
      geometry_msgs::msg::Point* point = marker->add_points();
      point->set_x(pt.x());
      point->set_y(pt.y());
      //marker.points.emplace_back(std::move(point));
    }
    //marker_array.markers.push_back(marker);
  }
  origin_occ_cluster_maker_pub_->Publish(marker_array);
}

void DebugTool::ClearTimeOutTopicShow() {
  double now = pnc::Time::NowInSeconds();
  if (now - last_planning_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
     std::ostringstream oss;
     oss  << std::fixed << std::setprecision(3) << "planning now: " << now
     << ", last planning time: " << last_planning_timestamp_.load(std::memory_order_relaxed)
     << ", diff time: " << now - last_planning_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    planning_debug_marker_pub_->Publish(marker_array);
    path_bound_marker_pub_->Publish(marker_array);
    last_path_bound_timestamp_.store(0.0, std::memory_order_relaxed);
  }

  if (now - last_reference_lines_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss  << std::fixed << std::setprecision(3) << "referline now: " << now
     << ", last reference time: " << last_reference_lines_timestamp_.load(std::memory_order_relaxed)
     << ", diff time: " << now -  last_reference_lines_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    pub_debug_marker_->Publish(marker_array);
  }
  
  if (now - last_em_obstalces_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss  << std::fixed << std::setprecision(3)<< "em object now: " << now
      << ", last em object time: " << last_em_obstalces_timestamp_.load(std::memory_order_relaxed)
      << ", diff time: " << now - last_em_obstalces_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    em_object_marker_pub_->Publish(marker_array);
  }

  if (now - last_em_lanes_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss  << std::fixed << std::setprecision(3)<< "em_lane now: " << now
      << ", last em_lane time: " << last_em_lanes_timestamp_.load(std::memory_order_relaxed)
      << ", diff time: " << now - last_em_lanes_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    em_lanes_marker_pub_->Publish(marker_array);
  }

  if (now - last_prediction_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss  << std::fixed << std::setprecision(3)<< "prediction now: " << now
      << ", last prediction time: " << last_prediction_timestamp_.load(std::memory_order_relaxed)
      << ", diff time: " << now - last_prediction_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    pred_traj_marker_pub_->Publish(marker_array);
  }

  if (now - last_lead_vehicle_tiemstamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss  << std::fixed << std::setprecision(3)<< "lead_vehicle now: " << now
       << ", last lead_vehicle time: " << last_lead_vehicle_tiemstamp_.load(std::memory_order_relaxed)
       << ", diff time: " << now - last_lead_vehicle_tiemstamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    lead_vehicle_marker_pub_->Publish(marker_array);
  }

  if (now - last_localization_timestamp_.load(std::memory_order_relaxed) > 0.5) {
    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_msg = marker_array->add_markers();
    clear_msg->set_action(visualization_msgs::msg::Marker::DELETEALL);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)<< "localization now: " << now
      << ", last localization time: " << last_localization_timestamp_.load(std::memory_order_relaxed)
      << ", diff time: " << now - last_localization_timestamp_.load(std::memory_order_relaxed);
    MLOG(DEBUG_TOOL, WARNING) << oss.str();
    ego_marker_pub_->Publish(marker_array);
  }
}

void DebugTool::LocalizationCallback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  if (!localization_) {
    localization_ =
        std::make_unique<localization_msgs::msg::LocalizeOutput>(*msg);
  } else {
    *localization_ = *msg;
    if (FLAGS_use_utm_coordinate) {
      x_1_ = localization_->global_localize_result().global_level().mercator_x();
      y_1_ = localization_->global_localize_result().global_level().mercator_y();
      theta_1_ = localization_->global_localize_result().global_level().yaw() + M_PI_2;
    } else {
      x_1_ = 0.0;
      y_1_ = 0.0;
      theta_1_ = 0.0;
    }
    v_1_ = localization_->local_localize_result().velocity_in_vehicle().x();
    a_1_ = localization_->local_localize_result().linear_acceleration_in_vehicle().x();
    roll_ = localization_->global_localize_result().global_level().roll();
    yawrate_ = localization_->local_localize_result().angular_velocity_in_vehicle().z();
  }
  last_localization_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);
  // publish tf
  static uint64_t count = 0;
  if (++count % 2 == 0)
    PublishTF();
}

void DebugTool::PublishTF() {
  geometry_msgs::msg::TransformStamped t;
  // t.header.stamp = this->get_clock()->now();
  t.mutable_header()->mutable_stamp()->set_sec(localization_->common_header().timestamp_sec());
  t.mutable_header()->mutable_stamp()->set_nanosec(
      (localization_->common_header().timestamp_sec() - t.header().stamp().sec()) * 1e9);
  t.mutable_header()->set_frame_id("local");
  t.set_child_frame_id("vehicle");

  t.mutable_transform()->mutable_translation()->set_x(localization_->local_localize_result().position().x());
  t.mutable_transform()->mutable_translation()->set_y(localization_->local_localize_result().position().y());
  t.mutable_transform()->mutable_translation()->set_z(0.0);
  Quaternion q;
  q.setRPY(0, 0, localization_->local_localize_result().euler_ypr().x());
  t.mutable_transform()->mutable_rotation()->set_x(q.x());
  t.mutable_transform()->mutable_rotation()->set_y(q.y());
  t.mutable_transform()->mutable_rotation()->set_z(q.z());
  t.mutable_transform()->mutable_rotation()->set_w(q.w());

  if (FLAGS_use_utm_coordinate) {
    t.mutable_transform()->mutable_translation()->set_x(localization_->global_localize_result().global_level().mercator_x() - x_1_);
    t.mutable_transform()->mutable_translation()->set_y(localization_->global_localize_result().global_level().mercator_y() - y_1_);
    t.mutable_transform()->mutable_translation()->set_z(0.0);
    Quaternion q;
    q.setRPY(0, 0, localization_->global_localize_result().global_level().yaw() + M_PI_2);
    t.mutable_transform()->mutable_rotation()->set_x(q.x());
    t.mutable_transform()->mutable_rotation()->set_y(q.y());
    t.mutable_transform()->mutable_rotation()->set_z(q.z());
    t.mutable_transform()->mutable_rotation()->set_w(q.w());
  }

  // t->mutable_header()->set_frame_id("vehicle";
  // t.child_frame_id = "local";
  // tf2::Transform tf2_tf;
  // tf2::fromMsg(t.transform, tf2_tf);
  // tf2_tf = tf2_tf.inverse();
  // t.transform = tf2::toMsg(tf2_tf);

  tf_br_->sendTransform(t);
  MLOG(DEBUG_TOOL, INFO) << "send tf message";
}

void DebugTool::TrailerDetectionCallback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  trailer_rec_time_ = pnc::Time::NowInSeconds();
  is_trailer_ = msg->valid();
  trailer_angle_ = msg->angle();  // vehicle
}

void DebugTool::V2VTrailerDetectionCallback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  v2v_trailer_rec_time_ = pnc::Time::NowInSeconds();
  is_v2v_trailer_ = msg->valid();
  v2v_trailer_angle_ = msg->angle();  // vehicle
}

void DebugTool::TrafficLightsCallback(
    const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg) {
  last_traffic_lights_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);
  traffic_lights_map_.clear();
  for (auto const& object : msg->objects()) {
    if (traffic_lights_map_.find(object.box3d().version()) !=
        traffic_lights_map_.end()) {
      continue;
    }
    if (object.type().type() ==
        perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN) {
      traffic_lights_map_[object.box3d().version()] = Color::RED;
    } else if (object.type().type() ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_MOVABLE) {
      traffic_lights_map_[object.box3d().version()] = Color::GREEN;
    } else if (object.type().type() ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_UNMOVABLE) {
      traffic_lights_map_[object.box3d().version()] = Color::YELLOW;
    }
  }
}

void DebugTool::EmlanesCallback(
    const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg) {
  em_lane_quality_ = msg->common_header().sequence_num();
  em_lane_source_ = msg->common_header().common_frame_id();
  last_em_lanes_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);

  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();

  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  marker_array->add_markers()->CopyFrom(clear_marker);

  std::unordered_set<int> emergency_lane_line_ids;
  for (const auto& lane : msg->lane_info()) {
    if (lane.lane_type() == pnc::LaneType::LAT_EMERGENCY) {
      emergency_lane_line_ids.insert(lane.leftline_id());
      emergency_lane_line_ids.insert(lane.rightline_id());
    }
    if (planning_traj_ != nullptr && lane.lane_id() == planning_traj_->lane_id()) {
      max_speed_limit_ = lane.max_speed_limit();
    }
  }

  for (const auto& lane_mark : msg->lane_mark()) {
    std::vector<deepway::pnc::Vec2d> points;

    if (lane_mark.pts_vehicle_coord_size() == 0) {
      // 得到每条车道线的方程和起止点
      float c0 = lane_mark.curve_vehicle_coord().c0();
      float c1 = lane_mark.curve_vehicle_coord().c1();
      float c2 = lane_mark.curve_vehicle_coord().c2();
      float c3 = lane_mark.curve_vehicle_coord().c3();
      float s_start = lane_mark.curve_vehicle_coord().start();
      float s_end = lane_mark.curve_vehicle_coord().end();

      // 在起止点区间内采样，得到离散点
      float s_diff = 0.5;
      int16_t n_pnt =
          (s_end > s_start) ? (int16_t(s_end - s_start) / s_diff) : 0;
      for (int16_t i = 0; i < n_pnt; i++) {
        double x = s_start + float(i) * s_diff - x_1_;
        double y = c0 + c1 * x + c2 * x * x + c3 * x * x * x - y_1_;
        points.emplace_back(x, y);
      }
    } else {
      double s_diff = 5.0;
      for (const auto& it : lane_mark.pts_vehicle_coord()) {
        if (points.empty()) {
          points.emplace_back(it.x() - x_1_, it.y() - y_1_);
        } else {
          deepway::pnc::Vec2d last_pt = points.back();
          if (std::hypot(it.x() - x_1_ - last_pt.x(), it.y() - y_1_ - last_pt.y()) > s_diff) {
            points.emplace_back(it.x() - x_1_, it.y() - y_1_);
          }
        }
      }
    }

     int new_id = 0;
     if (marker_array->markers_size() == 0) {
       new_id = 0;
     } else {
       new_id = marker_array->markers(marker_array->markers_size() - 1).id() + 1;
     }

    if (lane_mark.type() == 1 && emergency_lane_line_ids.find(lane_mark.id()) ==
                                   emergency_lane_line_ids.end()) {
      // sigle dash line
      SingleDashLine sdl(3, 3);
      sdl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        sdl.set_frame_id("local");
      }
      // sdl.set_lifetime_in_seconds(0.2);
      sdl.set_scale(0.15, 0.15, 0.15);
      sdl.set_points(points);
      sdl.set_rgba(1.0, 1.0, 1.0, 0.5);
      sdl.set_ns("other_lane");
      const auto& markers = sdl.GetMarkers(new_id);
      for (const auto& marker : markers) {
        marker_array->add_markers()->CopyFrom(marker);
      }
    } else {
      // single solid line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(1.0, 1.0, 1.0, 0.5);
      ssl.set_ns("other_lane");
      if (emergency_lane_line_ids.find(lane_mark.id()) !=
          emergency_lane_line_ids.end()) {
        ssl.set_rgba(1.0, 1.0, 1.0, 0.75);
        ssl.set_ns("emergency_lane");
      }
      marker_array->add_markers()->CopyFrom(ssl.GetMarker(new_id));
    }
  }

  // lane_center_lines
  double s_step = 0.0;
  for (const auto& lane_info : msg->lane_info()) {
    std::vector<deepway::pnc::Vec2d> points;

    if (lane_info.pts_center_size() == 0) {
      // 得到每条车道线的方程和起止点
      float c0 = lane_info.curve_center().c0();
      float c1 = lane_info.curve_center().c1();
      float c2 = lane_info.curve_center().c2();
      float c3 = lane_info.curve_center().c3();
      float s_start = lane_info.curve_center().start();
      float s_end = lane_info.curve_center().end();

      // 在起止点区间内采样，得到离散点
      float s_diff = 0.5;
      int16_t n_pnt =
          (s_end > s_start) ? (int16_t(s_end - s_start) / s_diff) : 0;
      for (int16_t i = 0; i < n_pnt; i++) {
        double x = s_start + float(i) * s_diff;
        double y = c0 + c1 * x + c2 * x * x + c3 * x * x * x - x_1_;
        points.emplace_back(x - x_1_, y - y_1_);
      }
    } else {
      double s_diff = 5.0;
      for (const auto& it : lane_info.pts_center()) {
        if (points.empty()) {
          points.emplace_back(it.x() - x_1_, it.y() - y_1_);
        } else {
          deepway::pnc::Vec2d last_pt = points.back();
          if (std::hypot(it.x() - x_1_ - last_pt.x(), it.y() - y_1_ - last_pt.y()) >
              s_diff) {
            points.emplace_back(it.x() - x_1_, it.y() - y_1_);
          }
        }
      }
    }

     int new_id = 0;
     if (marker_array->markers_size() == 0) {
       new_id = 0;
     } else {
       new_id = marker_array->markers(marker_array->markers_size() - 1).id() + 1;
     }

    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(points);
    ssl.set_rgba(1.0, 0.0, 0.0, 0.2);
    ssl.set_ns("center_line");
    marker_array->add_markers()->CopyFrom(ssl.GetMarker(new_id));

    ShowLaneID(s_step, std::to_string(lane_info.lane_id()),
               std::to_string(lane_info.lane_order()), points, marker_array);
    s_step += 5.0;

    // stop line
    if (lane_info.roadmark_id() != 0 && lane_info.roadmark_type() == 5) {
      // marker
      visualization_msgs::msg::Marker stop_line_marker;
      stop_line_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        stop_line_marker.mutable_header()->set_frame_id("local");
      }
      stop_line_marker.set_ns("stop_line");
      if (marker_array->markers_size() == 0) {
        stop_line_marker.set_id(0);
      } else {
        stop_line_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
      }
      stop_line_marker.set_type(visualization_msgs::msg::Marker::CUBE);
      stop_line_marker.set_action(visualization_msgs::msg::Marker::ADD);
      pnc::LineSegments line_seg(points);
      double s, l;
      line_seg.GetProjection({lane_info.mark_center().x() - x_1_, lane_info.mark_center().y() - y_1_},
                             &s, &l);
      double previous_x, previous_y;
      double previous_s = s - 1.0;
      line_seg.GetXY(previous_s, &previous_x, &previous_y);
      double project_x, project_y;
      line_seg.GetXY(s, &project_x, &project_y);
      double heading = (pnc::Vec2d(project_x, project_y) -
                        pnc::Vec2d(previous_x, previous_y))
                           .Angle();
      Quaternion temp_qua;
      temp_qua.setRPY(0.0, 0.0, heading);
      stop_line_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
      stop_line_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
      stop_line_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
      stop_line_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
      stop_line_marker.mutable_pose()->mutable_position()->set_x(project_x);
      stop_line_marker.mutable_pose()->mutable_position()->set_y(project_y);
      stop_line_marker.mutable_pose()->mutable_position()->set_z(0.0);
      stop_line_marker.mutable_scale()->set_x(0.3);
      stop_line_marker.mutable_scale()->set_y(lane_info.width());
      stop_line_marker.mutable_scale()->set_z(4);
      stop_line_marker.mutable_color()->set_a(1.0);
      stop_line_marker.mutable_color()->set_r(1.0);
      stop_line_marker.mutable_color()->set_g(1.0);
      stop_line_marker.mutable_color()->set_b(1.0);
      marker_array->add_markers()->CopyFrom(stop_line_marker);
      // info
      visualization_msgs::msg::Marker info_text;
      info_text.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        info_text.mutable_header()->set_frame_id("local");
      }
      info_text.set_ns("stop_line_info");
      if (marker_array->markers_size() == 0) {
        info_text.set_id(0);
      } else {
        info_text.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
      }
      info_text.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      info_text.set_action(visualization_msgs::msg::Marker::ADD);
      info_text.mutable_scale()->set_x(0.1);
      info_text.mutable_scale()->set_y(1);
      info_text.mutable_scale()->set_z(1);
      info_text.mutable_color()->set_r(1.0);
      info_text.mutable_color()->set_g(1.0);
      info_text.mutable_color()->set_b(1.0);
      info_text.mutable_color()->set_a(0.4);
      info_text.mutable_pose()->mutable_position()->set_x(lane_info.mark_center().x() - x_1_);
      info_text.mutable_pose()->mutable_position()->set_y(lane_info.mark_center().y() - y_1_);
      info_text.mutable_pose()->mutable_position()->set_z(0.0);
      info_text.set_text("STOP_LINE");
      marker_array->add_markers()->CopyFrom(info_text);

      // traffic light
      for (const auto& light : traffic_lights_map_) {
        std::string current_lane_id = std::to_string(lane_info.lane_id());
        current_lane_id += ',';
        bool traffic_ligth_in_lane = false;
        for (const auto& section : lane_info.hdmap_lane_data()) {
          std::string id = std::to_string(section.lane_id());
          id += ',';
          if (light.first.find(id) != std::string::npos) {
            traffic_ligth_in_lane = true;
            break;
          }
        }
        if (traffic_ligth_in_lane) {
          visualization_msgs::msg::Marker traffic_light_marker; 
          traffic_light_marker.mutable_header()->set_frame_id("vehicle");
          if (FLAGS_use_utm_coordinate) {
            traffic_light_marker.mutable_header()->set_frame_id("local");
          }
          traffic_light_marker.set_ns("traffic_light");
          if (marker_array->markers_size() == 0) {
            traffic_light_marker.set_id(0);
          } else {
            traffic_light_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
          }
          traffic_light_marker.set_type(visualization_msgs::msg::Marker::CYLINDER);
          traffic_light_marker.set_action(visualization_msgs::msg::Marker::ADD);
          traffic_light_marker.mutable_scale()->set_x(2.0);
          traffic_light_marker.mutable_scale()->set_y(2.0);
          traffic_light_marker.mutable_scale()->set_z(0.01);
          traffic_light_marker.mutable_color()->set_r(0.0);
          traffic_light_marker.mutable_color()->set_g(0.0);
          traffic_light_marker.mutable_color()->set_b(0.0);
          traffic_light_marker.mutable_color()->set_a(0.0);
          if (light.second == Color::RED) {
            traffic_light_marker.mutable_color()->set_r(1.0);
            traffic_light_marker.mutable_color()->set_g(0.0);
            traffic_light_marker.mutable_color()->set_b(0.0);
            traffic_light_marker.mutable_color()->set_a(0.5);
          } else if (light.second == Color::GREEN) {
            traffic_light_marker.mutable_color()->set_r(0.0);
            traffic_light_marker.mutable_color()->set_g(1.0);
            traffic_light_marker.mutable_color()->set_b(0.0);
            traffic_light_marker.mutable_color()->set_a(0.5);
          } else if (light.second == Color::YELLOW) {
            traffic_light_marker.mutable_color()->set_r(1.0);
            traffic_light_marker.mutable_color()->set_g(0.8);
            traffic_light_marker.mutable_color()->set_b(0.0);
            traffic_light_marker.mutable_color()->set_a(0.7);
          }
          traffic_light_marker.mutable_pose()->mutable_position()->set_x(project_x);
          traffic_light_marker.mutable_pose()->mutable_position()->set_y(project_y);
          traffic_light_marker.mutable_pose()->mutable_position()->set_z(3.0);
          marker_array->add_markers()->CopyFrom(traffic_light_marker);
          break;
        }
      }
    }
  }

  // road boundaries
  if (!msg->left_road_boudary_size() == 0) {
     double s_diff = 5.0;
    std::vector<deepway::pnc::Vec2d> left_boundary_points;
    for (const auto& it : msg->left_road_boudary()) {
      if (left_boundary_points.empty()) {
        left_boundary_points.emplace_back(it.x() - x_1_, it.y() - y_1_);
      } else {
        deepway::pnc::Vec2d last_pt = left_boundary_points.back();
        if (std::hypot(it.x() - x_1_ - last_pt.x(), it.y() - y_1_ - last_pt.y()) >
            s_diff) {
          left_boundary_points.emplace_back(it.x() - x_1_, it.y() - y_1_);
        }
      }
    }
     int new_id = 0;
     if (marker_array->markers_size() == 0) {
       new_id = 0;
     } else {
       new_id = marker_array->markers(marker_array->markers_size() - 1).id() + 1;
     }
    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(left_boundary_points);
    ssl.set_rgba(1.0, 0, 0.0, 0.8);
    ssl.set_ns("left_road_boundary");
    marker_array->add_markers()->CopyFrom(ssl.GetMarker(new_id));
  }
  if (!msg->right_road_boudary_size() == 0) {
    double s_diff = 5.0;
    std::vector<deepway::pnc::Vec2d> right_boundary_points;
    for (const auto& it : msg->right_road_boudary()) {
      if (right_boundary_points.empty()) {
        right_boundary_points.emplace_back(it.x() - x_1_, it.y() - y_1_);
      } else {
        deepway::pnc::Vec2d last_pt = right_boundary_points.back();
        if (std::hypot(it.x() - x_1_ - last_pt.x(), it.y() - y_1_ - last_pt.y()) >
            s_diff) {
          right_boundary_points.emplace_back(it.x() - x_1_, it.y() - y_1_);
        }
      }
    }
    int new_id = 0;
    if (marker_array->markers_size() == 0) {
       new_id = 0;
     } else {
       new_id = marker_array->markers(marker_array->markers_size() - 1).id() + 1;
     }
    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(right_boundary_points);
    ssl.set_rgba(0.0, 0.0, 1.0, 0.8);
    ssl.set_ns("right_road_boundary");
    marker_array->add_markers()->CopyFrom(ssl.GetMarker(new_id));
  }
  em_lanes_marker_pub_->Publish(marker_array);
}

/*
void DebugTool::VldCallback(
    const std::shared_ptr<perception_nn_msgs::msg::LaneLines>& msg) {
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  if (!use_vld_) {
    vld_marker_pub_->Publish(marker_array);
    return;
  }

  for (const auto& laneline : msg->lanelines) {
    MLOG(DEBUG_TOOL, DEBUG) << "laneline id: " << laneline.id;

    std::vector<deepway::pnc::Vec2d> points;
    for (const auto& point : laneline.line3d[0].points) {
      double x_rotated = point.x * cos(theta_1_) - point.y * sin(theta_1_);
      double y_rotated = point.x * sin(theta_1_) + point.y * cos(theta_1_);
      points.emplace_back(x_rotated, y_rotated);
    }
    
    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }

    // 实线: 1、3、5、7，虚线: 2、4、6、8，路沿: 9
    MLOG(DEBUG_TOOL, DEBUG) << "line3d type: " << laneline.line3d[0].type.laneline_type;
    if (laneline.line3d[0].type.laneline_type == 1 ||
        laneline.line3d[0].type.laneline_type == 3 ||
        laneline.line3d[0].type.laneline_type == 5 ||
        laneline.line3d[0].type.laneline_type == 7) {
      // sigle dash line
      SingleDashLine sdl(3, 3);
      sdl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        sdl.set_frame_id("local");
      }
      // sdl.set_lifetime_in_seconds(0.2);
      sdl.set_scale(0.15, 0.15, 0.15);
      sdl.set_points(points);
      sdl.set_rgba(0.0, 0.361, 1.0, 1.0);
      sdl.set_ns("other_lane");
      const auto& markers = sdl.GetMarkers(new_id);
      for (const auto& marker : markers) {
        marker_array.markers.push_back(marker);
      }
    } else if (laneline.line3d[0].type.laneline_type == 2 ||
               laneline.line3d[0].type.laneline_type == 4 ||
               laneline.line3d[0].type.laneline_type == 6 ||
               laneline.line3d[0].type.laneline_type == 8) {
      // single solid line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(0.0, 0.361, 1.0, 1.0);
      ssl.set_ns("other_lane");
      marker_array.markers.push_back(ssl.GetMarker(new_id));          
    } else {
      // gurb line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(1, 0.624, 0, 1.0);
      ssl.set_ns("other_lane");
      marker_array.markers.push_back(ssl.GetMarker(new_id));   
    }
  }

  vld_marker_pub_->publish(marker_array);
}
*/

void DebugTool::ShowLaneID(
    const double& s_step, const std::string& lane_id,
    const std::string& lane_order,
    const std::vector<deepway::pnc::Vec2d>& center_pts,
    std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array) {
  if (center_pts.empty()) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    marker.mutable_header()->set_frame_id("local");
  }
  marker.set_ns("lane_id");

  marker.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
  marker.set_action(visualization_msgs::msg::Marker::ADD);
  marker.mutable_scale()->set_z(1.5);
  marker.mutable_color()->set_r(0.0);
  marker.mutable_color()->set_g(1.0);
  marker.mutable_color()->set_b(1.0);
  marker.mutable_color()->set_a(0.6);

  double s = 0;
  double last_s = 0;

  for (int i = 0; i < center_pts.size(); ++i) {
    deepway::pnc::Vec2d pt = center_pts[i];
    if (i == 0) {
      s = 0;
      last_s = 0;
    } else {
      s += std::hypot(pt.x() - center_pts[i - 1].x(),
                      pt.y() - center_pts[i - 1].y());
    }

    if (i == 0 || i == center_pts.size() - 1 || s - last_s > 100.0) {
       if (marker_array->markers_size() == 0) {
       marker.set_id(0);
       } else {
         marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
       }

      marker.mutable_pose()->mutable_position()->set_x(pt.x());
      marker.mutable_pose()->mutable_position()->set_y(pt.y());
      marker.mutable_pose()->mutable_position()->set_z(0.0);
      marker.set_text(lane_id + "(" + lane_order + ")");
      marker_array->add_markers()->CopyFrom(marker);
      if (i == 0) {
        last_s = s + s_step;
      } else {
        last_s = s;
      }
    }
  }
}

void DebugTool::VehicleBodyCallback(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  if (!vehicle_body_) {
    vehicle_body_ = std::make_unique<chassis_msgs::msg::VehicleBodyInfo>(*msg);
  } else {
    *vehicle_body_ = *msg;
  }
}

void DebugTool::ChassisInfoCallback(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
  if (!chassis_info_) {
    chassis_info_ = std::make_unique<chassis_msgs::msg::ChassisInfo>(*msg);
  } else {
    *chassis_info_ = *msg;
  }
}

void DebugTool::SensorparamCallback(
    const std::shared_ptr<calibration_msgs::msg::TransForms>& msg) {
  if (!sensorparam_) {
    sensorparam_ = std::make_unique<calibration_msgs::msg::TransForms>(*msg);
  } else {
    *sensorparam_ = *msg;
  }
}

void DebugTool::ReferenceLinesCallback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg) {
  if (!planning_traj_) return;
  last_reference_lines_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);

  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  //for (auto iter = msg->reference_lines.begin(); iter != msg->reference_lines.end(); iter++) {
  for (auto& iter : msg->reference_lines()) {
    if (planning_traj_->scenario_type() !=
            planning_msgs::msg::Planning::VEHICLE_FOLLOW &&
        iter.type() == planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE) {
      continue;
    }
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ref_marker.mutable_header()->set_frame_id("local");
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.set_ns("refline");
    if (debug_marker->markers_size() == 0) {
      ref_marker.set_id(0);
    } else {
      ref_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }

    ref_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    ref_marker.set_action(visualization_msgs::msg::Marker::ADD);
    ref_marker.mutable_scale()->set_x(0.1);
    ref_marker.mutable_scale()->set_y(0.1);
    ref_marker.mutable_scale()->set_z(0.1);
    ref_marker.mutable_color()->set_r(0.5);
    ref_marker.mutable_color()->set_g(1.0);
    ref_marker.mutable_color()->set_b(0.0);
    ref_marker.mutable_color()->set_a(0.3f);
    if (iter.type() == planning_msgs::msg::ReferenceLine::LEAD_VEHICLE) {
      ref_marker.mutable_scale()->set_x(0.2f);
      ref_marker.mutable_scale()->set_y(0.2f);
      ref_marker.mutable_scale()->set_z(0.2f);
      ref_marker.mutable_color()->set_r(0.5f);
      ref_marker.mutable_color()->set_g(1.0f);
      ref_marker.mutable_color()->set_b(0.0f);
      ref_marker.mutable_color()->set_a(1.0f);
    }
    else if (iter.type() ==
               planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE) {
      ref_marker.mutable_scale()->set_x(0.12f);
      ref_marker.mutable_scale()->set_y(0.12f);
      ref_marker.mutable_scale()->set_z(0.12f);
      ref_marker.mutable_color()->set_r(1.0f);
      ref_marker.mutable_color()->set_g(1.0f);
      ref_marker.mutable_color()->set_b(0.0f);
      ref_marker.mutable_color()->set_a(0.8f);
    }

    //const auto& ref_points = iter->reference_points;
    //for (int i = 0; i < ref_points.size(); i++) {
    for (const auto& ref_points : iter.reference_points()) {
      geometry_msgs::msg::Point* point = ref_marker.add_points();
      point->set_x(ref_points.x()- x_1_);
      point->set_y(ref_points.y() - y_1_);
      //ref_marker.points.emplace_back(std::move(point));
    }
    debug_marker->add_markers()->CopyFrom(ref_marker);
    CalculateOverlapPoints(iter, debug_marker);

    if (iter.type() != planning_msgs::msg::ReferenceLine::LEAD_VEHICLE ||
        iter.turn_signal() == common_msgs::msg::VehicleSignal::TURN_NONE || 
        (std::fabs(iter.turn_point().x()) < 1e-10 && 
         std::fabs(iter.turn_point().y()) < 1e-10)) {
      continue;
    }

    visualization_msgs::msg::Marker turn_marker;
    turn_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      turn_marker.mutable_header()->set_frame_id("local");
    }
    // turn_marker.header.stamp = this->get_clock()->now();
    turn_marker.set_ns("refline");
     if (debug_marker->markers_size() == 0) {
       turn_marker.set_id(0);
     } else {
       turn_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
     }

    turn_marker.set_type(visualization_msgs::msg::Marker::SPHERE);
    turn_marker.set_action(visualization_msgs::msg::Marker::ADD);
    turn_marker.mutable_pose()->mutable_position()->set_x(iter.turn_point().x() - x_1_);
    turn_marker.mutable_pose()->mutable_position()->set_y(iter.turn_point().y() - y_1_);

    turn_marker.mutable_pose()->mutable_position()->set_z(0.0);
    turn_marker.mutable_pose()->mutable_orientation()->set_x(0.0);
    turn_marker.mutable_pose()->mutable_orientation()->set_y(0.0);
    turn_marker.mutable_pose()->mutable_orientation()->set_z(0.0);
    turn_marker.mutable_pose()->mutable_orientation()->set_w(1.0);

    turn_marker.mutable_scale()->set_x(2.0f);
    turn_marker.mutable_scale()->set_y(2.0f);
    turn_marker.mutable_scale()->set_z(0.0);
    turn_marker.mutable_color()->set_r(1.0f);
    turn_marker.mutable_color()->set_g(0.65f);
    turn_marker.mutable_color()->set_b(0.0f);
    turn_marker.mutable_color()->set_a(1.0f);

    debug_marker->add_markers()->CopyFrom(turn_marker);

    visualization_msgs::msg::Marker arrow_marker;
    arrow_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      arrow_marker.mutable_header()->set_frame_id("local");
    }
    // arrow_marker.header.stamp = this->get_clock()->now();
    arrow_marker.set_ns("refline");
    if (debug_marker->markers_size() == 0) {
      arrow_marker.set_id(0);
    } else {
      arrow_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    arrow_marker.set_type(visualization_msgs::msg::Marker::ARROW);
    arrow_marker.set_action(visualization_msgs::msg::Marker::ADD);
    arrow_marker.mutable_pose()->mutable_position()->set_x(iter.turn_point().x() - x_1_);
    arrow_marker.mutable_pose()->mutable_position()->set_y(iter.turn_point().y() - y_1_);
    arrow_marker.mutable_pose()->mutable_position()->set_z(0.0);

    Quaternion q;
    if (iter.turn_signal() == common_msgs::msg::VehicleSignal::TURN_LEFT) {
      q.setRPY(0, 0, iter.turn_theta() + M_PI_2);
    } else {
      q.setRPY(0, 0, iter.turn_theta() - M_PI_2);
    }
    
    arrow_marker.mutable_pose()->mutable_orientation()->set_x(q.x());
    arrow_marker.mutable_pose()->mutable_orientation()->set_y(q.y());
    arrow_marker.mutable_pose()->mutable_orientation()->set_z(q.z());
    arrow_marker.mutable_pose()->mutable_orientation()->set_w(q.w());

    arrow_marker.mutable_scale()->set_x(5.0f);
    arrow_marker.mutable_scale()->set_y(0.5f);
    arrow_marker.mutable_scale()->set_z(0.0001f);
    arrow_marker.mutable_color()->set_r(1.0f);
    arrow_marker.mutable_color()->set_g(0.65f);
    arrow_marker.mutable_color()->set_b(0.0f);
    arrow_marker.mutable_color()->set_a(1.0f);
    debug_marker->add_markers()->CopyFrom(arrow_marker);
  }

  pub_debug_marker_->Publish(debug_marker);
}

void DebugTool::OriginReferenceLinesCallback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg) {
  //visualization_msgs::msg::MarkerArray debug_marker;
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  //for (auto iter = msg->reference_lines.begin(); iter != msg->reference_lines.end(); iter++) {
  for (auto& iter : msg->reference_lines()) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ref_marker.mutable_header()->set_frame_id("local");
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.set_ns("refline");
     if (debug_marker->markers_size() == 0) {
       ref_marker.set_id(0);
     } else {
       ref_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
     }
    ref_marker.set_type(visualization_msgs::msg::Marker::LINE_LIST);
    ref_marker.set_action(visualization_msgs::msg::Marker::ADD);
    ref_marker.mutable_scale()->set_x(0.1);
    ref_marker.mutable_scale()->set_y(0.1);
    ref_marker.mutable_scale()->set_z(0.1);
    ref_marker.mutable_color()->set_r(0.5);
    ref_marker.mutable_color()->set_g(1.0);
    ref_marker.mutable_color()->set_b(0.0);
    ref_marker.mutable_color()->set_a(0.3f);
    if (iter.type() == planning_msgs::msg::ReferenceLine::LEAD_VEHICLE) {
      ref_marker.mutable_scale()->set_x(0.2f);
      ref_marker.mutable_scale()->set_y(0.2f);
      ref_marker.mutable_scale()->set_z(0.2f);
      ref_marker.mutable_color()->set_r(0.5f);
      ref_marker.mutable_color()->set_g(1.0f);
      ref_marker.mutable_color()->set_b(0.0f);
      ref_marker.mutable_color()->set_a(1.0f);
    }

    //const auto& ref_points = iter->reference_points;
    for (int i = 0; i + 5 < iter.reference_points_size(); i += 10) {
      // 每隔10个点画一条线（5个空隙 + 5个画线）
      geometry_msgs::msg::Point* p_start = ref_marker.add_points();
      geometry_msgs::msg::Point* p_end = ref_marker.add_points();
      p_start->set_x(iter.reference_points(i).x() - x_1_);
      p_start->set_y(iter.reference_points(i).y() - y_1_);
      p_end->set_x(iter.reference_points(i + 5).x() - x_1_);
      p_end->set_y(iter.reference_points(i + 5).y() - y_1_);

      //ref_marker.points.emplace_back(p_start);
      //ref_marker.points.emplace_back(p_end);
    }
    debug_marker->add_markers()->CopyFrom(ref_marker);
  }

  pub_origin_debug_marker_->Publish(debug_marker);
}

void DebugTool::CalculateOverlapPoints(
    const planning_msgs::msg::ReferenceLine& reference_line,
    std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array) {
  if (!marker_array) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    marker.mutable_header()->set_frame_id("local");
  }
  //marker.header.stamp = this->get_clock()->now();
  marker.set_ns("refline");
   if (marker_array->markers_size() == 0) {
     marker.set_id(0);
   } else {
     marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
   }
  marker.set_type(visualization_msgs::msg::Marker::POINTS);
  marker.set_action(visualization_msgs::msg::Marker::ADD);
  marker.mutable_scale()->set_x(1.0);
  marker.mutable_scale()->set_y(1.0);
  marker.mutable_scale()->set_z(0.1);
  marker.mutable_color()->set_r(0.5f);
  marker.mutable_color()->set_g(1.0);
  marker.mutable_color()->set_b(0.0);
  marker.mutable_color()->set_a(0.8f);
  
  for (const auto point : reference_line.overlape_points()) {
    geometry_msgs::msg::Point* pt = marker.add_points();
    pt->set_x(point.x()- x_1_);
    pt->set_y(point.y() - y_1_);
    //marker.points.emplace_back(std::move(pt));
  }
  marker_array->add_markers()->CopyFrom(marker);
}

// prls
void DebugTool::CalculateOverlapPoints(
    const perception_em_msgs::msg::PredictionReferenceLine& reference_line,
    std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array) {
  if (!marker_array) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    marker.mutable_header()->set_frame_id("local");
  }
  //marker.header.stamp = this->get_clock()->now();
  marker.set_ns("refline");
  if (marker_array->markers_size() == 0) {
    marker.set_id(0);
  } else {
    marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
  }
  marker.set_type(visualization_msgs::msg::Marker::POINTS);
  marker.set_action(visualization_msgs::msg::Marker::ADD);
  marker.mutable_scale()->set_x(1.0);
  marker.mutable_scale()->set_y(1.0);
  marker.mutable_scale()->set_z(0.1);
  marker.mutable_color()->set_r(1.0);
  marker.mutable_color()->set_g(1.0);
  marker.mutable_color()->set_b(0.0);
  marker.mutable_color()->set_a(0.8f);

  for (const auto point : reference_line.overlap_points()) {
    geometry_msgs::msg::Point* pt = marker.add_points();
    pt->set_x(point.x() - x_1_);
    pt->set_y(point.y() - y_1_);
    //marker.points.emplace_back(std::move(pt));
  }
  marker_array->add_markers()->CopyFrom(marker);
}

void DebugTool::PRLsCallback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionReferenceLines>& msg) {
  //visualization_msgs::msg::MarkerArray debug_marker;
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  //for (auto iter = msg->prls.begin();
  //     iter != msg->prls.end(); iter++) {
  for (auto& iter : msg->prls()) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ref_marker.mutable_header()->set_frame_id("local");
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.set_ns("refline");
     if (debug_marker->markers_size() == 0) {
       ref_marker.set_id(0);
     } else {
       ref_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
     }
    ref_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    ref_marker.set_action(visualization_msgs::msg::Marker::ADD);
    ref_marker.mutable_scale()->set_x(0.1);
    ref_marker.mutable_scale()->set_y(0.1);
    ref_marker.mutable_scale()->set_z(0.1);
    ref_marker.mutable_color()->set_r(1.0);
    ref_marker.mutable_color()->set_g(1.0);
    ref_marker.mutable_color()->set_b(0.0);
    ref_marker.mutable_color()->set_a(0.3f);
    MLOG(DEBUG_TOOL, DEBUG) << "PRL type: " << iter.type();
    if (iter.type() ==
        perception_em_msgs::msg::PredictionReferenceLine::LEAD_VEHICLE) {
      ref_marker.mutable_scale()->set_x(0.3f);
      ref_marker.mutable_scale()->set_y(0.3f);
      ref_marker.mutable_scale()->set_z(0.3f);
      ref_marker.mutable_color()->set_r(1.0f);
      ref_marker.mutable_color()->set_g(1.0f);
      ref_marker.mutable_color()->set_b(0.0f);
      ref_marker.mutable_color()->set_a(1.0f);
    }

    //const auto& ref_points = iter->reference_points;
    //for (int i = 0; i < ref_points.size(); i++) {
    for (const auto& ref_points : iter.reference_points()) {
      geometry_msgs::msg::Point* point = ref_marker.add_points();
      point->set_x(ref_points.x()- x_1_);
      point->set_y(ref_points.y() - y_1_);
      //ref_marker.points.emplace_back(std::move(point));
    }
    debug_marker->add_markers()->CopyFrom(ref_marker);
    CalculateOverlapPoints(iter, debug_marker);

    // if (iter->type !=
    //         perception_em_msgs::msg::PredictionReferenceLine::LEAD_VEHICLE ||
    //     iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_NONE ||
    //     (std::fabs(iter->turn_point.x) < 1e-10 &&
    //      std::fabs(iter->turn_point.y) < 1e-10)) {
    //   continue;
    // }

    // visualization_msgs::msg::Marker turn_marker;
    // turn_marker->mutable_header()->set_frame_id("vehicle";
    // if (FLAGS_use_utm_coordinate) {
    //   turn_marker->mutable_header()->set_frame_id("local";
    // }
    // // turn_marker.header.stamp = this->get_clock()->now();
    // turn_marker->set_ns("refline";
    // if (debug_marker->markers_size() == 0) {
    //   turn_marker->set_id(0;
    // } else {
    //   turn_marker->set_id(debug_marker.markers.back().id + 1;
    // }

    // turn_marker->set_type(visualization_msgs::msg::Marker::SPHERE;
    // turn_marker->set_action(visualization_msgs::msg::Marker::ADD;
    // turn_marker->mutable_pose()->mutable_position()->set_x = iter->turn_point.x - x_1_;
    // turn_marker->mutable_pose()->mutable_position()->set_y = iter->turn_point.y - y_1_;

    // turn_marker->mutable_pose()->mutable_position()->set_z = 0.0;
    // turn_marker->mutable_pose()->mutable_orientation()->set_x = 0.0;
    // turn_marker->mutable_pose()->mutable_orientation()->set_y = 0.0;
    // turn_marker->mutable_pose()->mutable_orientation()->set_z = 0.0;
    // turn_marker->mutable_pose()->mutable_orientation()->set_w = 1.0;

    // turn_marker->mutable_scale()->set_x = 2.0f;
    // turn_marker->mutable_scale()->set_y = 2.0f;
    // turn_marker->mutable_scale()->set_z = 0.0;
    // turn_marker->mutable_color()->set_r = 1.0f;
    // turn_marker->mutable_color()->set_g = 0.65f;
    // turn_marker->mutable_color()->set_b = 0.0f;
    // turn_marker->mutable_color()->set_a = 1.0f;

    // debug_marker.markers.push_back(turn_marker);

    // visualization_msgs::msg::Marker arrow_marker;
    // arrow_marker->mutable_header()->set_frame_id("vehicle";
    // if (FLAGS_use_utm_coordinate) {
    //   arrow_marker->mutable_header()->set_frame_id("local";
    // }
    // // arrow_marker.header.stamp = this->get_clock()->now();
    // arrow_marker->set_ns("refline";
    // if (debug_marker->markers_size() == 0) {
    //   arrow_marker->set_id(0;
    // } else {
    //   arrow_marker->set_id(debug_marker.markers.back().id + 1;
    // }
    // arrow_marker->set_type(visualization_msgs::msg::Marker::ARROW;
    // arrow_marker->set_action(visualization_msgs::msg::Marker::ADD;
    // arrow_marker->mutable_pose()->mutable_position()->set_x = iter->turn_point.x - x_1_;
    // arrow_marker->mutable_pose()->mutable_position()->set_y = iter->turn_point.y - y_1_;
    // arrow_marker->mutable_pose()->mutable_position()->set_z = 0.0;

    // tf2::Quaternion q;
    // if (iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_LEFT) {
    //   q.setRPY(0, 0, iter->turn_theta + M_PI_2);
    // } else {
    //   q.setRPY(0, 0, iter->turn_theta - M_PI_2);
    // }

    // arrow_marker->mutable_pose()->mutable_orientation()->set_x = q.x();
    // arrow_marker->mutable_pose()->mutable_orientation()->set_y = q.y();
    // arrow_marker->mutable_pose()->mutable_orientation()->set_z = q.z();
    // arrow_marker->mutable_pose()->mutable_orientation()->set_w = q.w();

    // arrow_marker->mutable_scale()->set_x = 5.0f;
    // arrow_marker->mutable_scale()->set_y = 0.5f;
    // arrow_marker->mutable_scale()->set_z = 0.0001f;
    // arrow_marker->mutable_color()->set_r = 1.0f;
    // arrow_marker->mutable_color()->set_g = 0.65f;
    // arrow_marker->mutable_color()->set_b = 0.0f;
    // arrow_marker->mutable_color()->set_a = 1.0f;
    // debug_marker.markers.push_back(arrow_marker);
  }

  MLOG(DEBUG_TOOL, DEBUG) << "PRLs to rviz!";
  pub_prediction_debug_marker_->Publish(debug_marker);
}
// prls

void DebugTool::PredictionObstaclesCallback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
  //visualization_msgs::msg::MarkerArray marker_array;
  last_prediction_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  marker_array->add_markers()->CopyFrom(clear_marker);

  // traj
  for (auto const& pre_obstacle : msg->prediction_obstacle()) {
    visualization_msgs::msg::Marker marker;
    marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      marker.mutable_header()->set_frame_id("local");
    }
    marker.set_ns("object_trajectory");
    if (marker_array->markers_size() == 0) {
      marker.set_id(0);
    } else {
      marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    marker.set_type(visualization_msgs::msg::Marker::SPHERE_LIST);
    marker.set_action(visualization_msgs::msg::Marker::ADD);
    marker.mutable_scale()->set_x(0.7);
    marker.mutable_scale()->set_y(0.7);
    marker.mutable_scale()->set_z(0.7);
    marker.mutable_color()->set_r(1.0);
    marker.mutable_color()->set_g(1.0);
    marker.mutable_color()->set_b(1.0);
    marker.mutable_color()->set_a(0.6);

    for (const auto& pred_traj : pre_obstacle.prediction_trajectory()) {
      marker.clear_points();
      for (const auto& traj_point : pred_traj.trajectory()) {
        geometry_msgs::msg::Point* point = marker.add_points();
        point->set_x(traj_point.path_point().x() - x_1_);
        point->set_y(traj_point.path_point().y() - y_1_);
        //marker.points.emplace_back(std::move(point));
      }

      if (marker.points_size() >= 2) {
        const auto& first = marker.points(0);
        const auto& last = marker.points(marker.points_size() - 1);
        double dis =
            std::hypot(first.x() - last.x(), first.y() - last.y());
            //std::hypot(marker.points.front().x - marker.points.back().x,
            //           marker.points.front().y - marker.points.back().y);
        if (dis < 0.5) {
          marker.set_type(visualization_msgs::msg::Marker::SPHERE_LIST);
        } else {
          marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
        }
      }

      marker_array->add_markers()->CopyFrom(marker);
    }
  }

  //  model
  for (auto const& pre_obstacle : msg->prediction_obstacle()) {
    const auto& obstacle = pre_obstacle.perception_obstacle();
    visualization_msgs::msg::Marker marker;
    marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      marker.mutable_header()->set_frame_id("local");
    }
    marker.set_ns("object_model");
    if (marker_array->markers_size() == 0) {
      marker.set_id(0);
    } else {
      marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    marker.set_type(visualization_msgs::msg::Marker::CUBE);
    marker.set_action(visualization_msgs::msg::Marker::ADD);
    marker.mutable_pose()->mutable_position()->set_x(obstacle.position().x() - x_1_);
    marker.mutable_pose()->mutable_position()->set_y(obstacle.position().y() - y_1_);
    marker.mutable_pose()->mutable_position()->set_z(obstacle.position().z());
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.theta());
    marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker.mutable_scale()->set_x(obstacle.length());  // obstacle.length);
    marker.mutable_scale()->set_y(obstacle.width());   // obstacle.width);
    marker.mutable_scale()->set_z(obstacle.height());
    marker.mutable_color()->set_a(0.7);
    marker.mutable_color()->set_r(0.0);
    marker.mutable_color()->set_g(1.0);
    marker.mutable_color()->set_b(0.0);
    marker_array->add_markers()->CopyFrom(marker);
  }

  // info
  for (auto const& pre_obstacle : msg->prediction_obstacle()) {
    const auto& obstacle = pre_obstacle.perception_obstacle();
    visualization_msgs::msg::Marker marker;
    marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      marker.mutable_header()->set_frame_id("local");
    }
    marker.set_ns("object_info");
    if (marker_array->markers_size() == 0) {
      marker.set_id(0);
    } else {
     marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    marker.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    marker.set_action(visualization_msgs::msg::Marker::ADD);
    marker.mutable_scale()->set_z(0.5);
    marker.mutable_color()->set_r(1.0);
    marker.mutable_color()->set_g(1.0);
    marker.mutable_color()->set_b(1.0);
    marker.mutable_color()->set_a(1.0);
    marker.mutable_pose()->mutable_position()->set_x(obstacle.position().x() - x_1_);
    marker.mutable_pose()->mutable_position()->set_y(obstacle.position().y() - y_1_);
    marker.mutable_pose()->mutable_position()->set_z(0.0);

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    const double obstacle_speed =
        std::hypot(obstacle.velocity().x(), obstacle.velocity().y()) *
        sign(obstacle.velocity().x());

    std::stringstream ss;
    ss << std::fixed;
    ss << "id:" << obstacle.id() << "\n"
       << "type:" << ToObsTypeString(obstacle.type())
       << " st_type:" << ToObsSubTypeString(obstacle.sub_type()) << "\n"
       << "x:" << std::fixed << std::setprecision(3) << obstacle.position().x()
       << " y:" << std::fixed << std::setprecision(3) << obstacle.position().y()
       << "\n"
       << "heading:" << std::fixed << std::setprecision(3) << obstacle.theta()
       << " v:" << std::fixed << std::setprecision(3) << obstacle_speed << "\n"
       << "length:" << std::fixed << std::setprecision(3) << obstacle.length()
       << " width:" << std::fixed << std::setprecision(3) << obstacle.width()
       << "\n";
    if (!pre_obstacle.prediction_trajectory_size() == 0) {
      ss << "maneuver_type:"
         << ToPredictionManeuverTypeString(
                pre_obstacle.prediction_trajectory(0).maneuver_type())
         << "\n"
         << "maneuver_pr:" << std::fixed << std::setprecision(3)
         << pre_obstacle.prediction_trajectory(0).probability() << "\n";
    }

    marker.set_text(ss.str());

    marker_array->add_markers()->CopyFrom(marker);
  }

  // publish marker_array
  pred_traj_marker_pub_->Publish(marker_array);
}

void DebugTool::PredictionLeadVehicleCallback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg_ptr) {
  last_lead_vehicle_tiemstamp_.store(msg_ptr->common_header().timestamp_sec(), std::memory_order_relaxed);
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  // display tractor model
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  marker_array->add_markers()->CopyFrom(clear_marker);

  if (!pre_lead_vehicle_) {
    pre_lead_vehicle_ = std::make_unique<perception_em_msgs::msg::PredictionLeadVehicles>(*msg_ptr);
    // lead_vehicle_marker_pub_->Publish(marker_array);
  } else {
    *pre_lead_vehicle_ = *msg_ptr;
  }

  if (!psm_state_) {
    lead_vehicle_marker_pub_->Publish(marker_array);
    return;
  }

  int lead_vehicle_id = 99990;
  lead_vehicle_id = int(99990) + psm_state_->self_state().vehicle_pos() - 1;
  perception_em_msgs::msg::PredictionLeadVehicle msg;
  find_lead_vehicle_ = false;
  for (const auto& lead_vehicle : msg_ptr->prediction_lead_vehicle()) {
    if (lead_vehicle_id == lead_vehicle.id()) {
      msg = lead_vehicle;
      find_lead_vehicle_ = true;
    }
  }
  if (!find_lead_vehicle_) {
    lead_vehicle_marker_pub_->Publish(marker_array);
    return;
  }

  if (!lead_vehicle_) {
    lead_vehicle_ = std::make_unique<perception_em_msgs::msg::PredictionLeadVehicle>(msg);
  } else {
    *lead_vehicle_ = msg;
  }

  double x = msg.global_localize_state().x();
  double y = msg.global_localize_state().y();
  double theta = msg.global_localize_state().theta();
  if (!FLAGS_use_utm_coordinate) {
    x = msg.prediction_obstacle().perception_obstacle().position().x();
    y = msg.prediction_obstacle().perception_obstacle().position().y();
    theta = msg.prediction_obstacle().perception_obstacle().theta();
  }

  // tractor box back axle center
  double em_length = msg.prediction_obstacle().perception_obstacle().length();
  double em_width = msg.prediction_obstacle().perception_obstacle().width();

  double lead_shift_dis =
      em_length / 2 - (front_edge_to_center_ + rear_axle_to_center_);
  x = x + lead_shift_dis * cos(theta);
  y = y + lead_shift_dis * sin(theta);

  // trailer length
  double trailer_length =
      em_length - (front_edge_to_center_ + rear_axle_to_center_ +
                   tractor_rear_axle_to_hitch_);
  double trailer_width = em_width;
  MLOG(DEBUG_TOOL, DEBUG) << "trailer_length: " << trailer_length;

  // display tractor model
  visualization_msgs::msg::Marker tractor_marker;
  // tractor_marker.mutable_header()->set_frame_id("local";
  tractor_marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    tractor_marker.mutable_header()->set_frame_id("local");
  }
  // tractor_marker.header.stamp = this->get_clock()->now();
  tractor_marker.set_ns("lead_vehicle");
  if (marker_array->markers_size() == 0) {
    tractor_marker.set_id(0);
  } else {
    tractor_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
  }
  tractor_marker.set_type(1);
  tractor_marker.set_action(0);
  tractor_marker.mutable_scale()->set_x(tractor_length_);
  tractor_marker.mutable_scale()->set_y(tractor_width_);
  tractor_marker.mutable_scale()->set_z(tractor_height_);
  // tractor_marker.mutable_scale()->set_x(msg.prediction_obstacle().perception_obstacle().length());
  // tractor_marker.mutable_scale()->set_y(msg.prediction_obstacle().perception_obstacle().width());
  // tractor_marker.mutable_scale()->set_z(msg.prediction_obstacle().perception_obstacle().height());
  // Orange
  tractor_marker.mutable_color()->set_b(0);
  tractor_marker.mutable_color()->set_g(0.65);
  tractor_marker.mutable_color()->set_r(1.0);
  tractor_marker.mutable_color()->set_a(0.5);

  double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;
  double tractor_box_center_x = x + shift_dis * std::cos(theta);
  double tractor_box_center_y = y + shift_dis * std::sin(theta);
  if (FLAGS_use_utm_coordinate) {
    tractor_box_center_x = x + shift_dis * std::cos(theta);
    tractor_box_center_y = y + shift_dis * std::sin(theta);
  }

  // MLOG(DEBUG_TOOL, DEBUG) << "tractor(x, y): " << tractor_box_center_x << ", "
  //       << tractor_box_center_y;

  tractor_marker.mutable_pose()->mutable_position()->set_x(tractor_box_center_x - x_1_);
  tractor_marker.mutable_pose()->mutable_position()->set_y(tractor_box_center_y - y_1_);
  // MLOG(DEBUG_TOOL, ERROR) << "lead vehicle pose: " << (tractor_box_center_x - x_1_) << ", " << (tractor_box_center_y - y_1_);
  tractor_marker.mutable_pose()->mutable_position()->set_z(0.0);
  Quaternion temp_qua;

  temp_qua.setRPY(0.0, 0.0, theta);
  if (FLAGS_use_utm_coordinate) {
    temp_qua.setRPY(0.0, 0.0, theta);
  }
  tractor_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
  tractor_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
  tractor_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
  tractor_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
  marker_array->add_markers()->CopyFrom(tractor_marker);

  // display trailer model
  MLOG(DEBUG_TOOL, DEBUG) << "is_v2v_trailer_: " << is_v2v_trailer_;
  if (is_v2v_trailer_ && pnc::Time::NowInSeconds() - v2v_trailer_rec_time_ < 1.0) {
    visualization_msgs::msg::Marker trailer_marker;
    trailer_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      trailer_marker.mutable_header()->set_frame_id("local");
    }
    trailer_marker.set_ns("trailer");
    // trailer_marker.set_id(++unique_id);
    if (marker_array->markers_size() == 0) {
      trailer_marker.set_id(0);
    } else {
      trailer_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    trailer_marker.set_type(1);
    trailer_marker.set_action(0);
    trailer_marker.mutable_scale()->set_x(trailer_length);
    trailer_marker.mutable_scale()->set_y(trailer_width);
    trailer_marker.mutable_scale()->set_z(trailer_height_);
    trailer_marker.mutable_color()->set_b(1.0);
    trailer_marker.mutable_color()->set_g(1.0);
    trailer_marker.mutable_color()->set_r(1.0);
    trailer_marker.mutable_color()->set_a(0.4);

    // hinge point
    double trailer_angle = v2v_trailer_angle_ + theta;
    // double hinge_x = 0.0 - tractor_rear_axle_to_hitch_;
    // double hinge_y = 0.0;
    // if (FLAGS_use_utm_coordinate) {
    //   hinge_x = x - tractor_rear_axle_to_hitch_ * std::cos(theta);
    //   hinge_y = y - tractor_rear_axle_to_hitch_ * std::sin(theta);
    // }
    double hinge_x = x - tractor_rear_axle_to_hitch_ * std::cos(theta);
    double hinge_y = y - tractor_rear_axle_to_hitch_ * std::sin(theta);

    // // trailer point
    // double trailer_x = hinge_x - trailer_wheel_base_ * std::cos(trailer_angle);
    // double trailer_y = hinge_y - trailer_wheel_base_ * std::sin(trailer_angle);

    // shift_dis = (trailer_length_) / 2.0 - trailer_rear_to_back_;
    // double trailer_box_center_x =
    //     trailer_x + shift_dis * std::cos(trailer_angle);
    // double trailer_box_center_y =
    //     trailer_y + shift_dis * std::sin(trailer_angle);

    double trailer_box_center_x = hinge_x - trailer_length / 2 * std::cos(trailer_angle);
    double trailer_box_center_y = hinge_y - trailer_length / 2 * std::sin(trailer_angle);

    MLOG(DEBUG_TOOL, DEBUG) << "trailer(x, y): " << trailer_box_center_x << ", "
         << trailer_box_center_y;

    trailer_marker.mutable_pose()->mutable_position()->set_x(trailer_box_center_x - x_1_);
    trailer_marker.mutable_pose()->mutable_position()->set_y(trailer_box_center_y - y_1_);
    trailer_marker.mutable_pose()->mutable_position()->set_z(0.0);
    temp_qua.setRPY(0.0, 0.0, trailer_angle);
    trailer_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    trailer_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    trailer_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    trailer_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker_array->add_markers()->CopyFrom(trailer_marker);
  }

  // prediction traj
  visualization_msgs::msg::Marker marker;
  marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    marker.mutable_header()->set_frame_id("local");
  }
  marker.set_ns("lead_vehicle_trajectory");
  marker.set_type(visualization_msgs::msg::Marker::SPHERE_LIST);
  marker.set_action(visualization_msgs::msg::Marker::ADD);
  marker.mutable_scale()->set_x(0.7);
  marker.mutable_scale()->set_y(0.7);
  marker.mutable_scale()->set_z(0.7);
  marker.mutable_color()->set_r(1.0);
  marker.mutable_color()->set_g(1.0);
  marker.mutable_color()->set_b(1.0);
  marker.mutable_color()->set_a(0.6);

  marker.clear_points();
  for (const auto& traj : msg.prediction_obstacle().prediction_trajectory()) {
    for (const auto& traj_point : traj.trajectory()) {
      geometry_msgs::msg::Point* point = marker.add_points();
      point->set_x(traj_point.path_point().x() - x_1_);
      point->set_y(traj_point.path_point().y() - y_1_);
      //marker.points.emplace_back(std::move(point));
    }
  }

  if (marker.points_size() >= 2) {
    const auto& first = marker.points(0);
    const auto& last = marker.points(marker.points_size() - 1);
    double dis =
        std::hypot(first.x() - last.x(),
                    first.y() - last.y());
    if (dis < 0.5) {
      marker.set_type(visualization_msgs::msg::Marker::SPHERE_LIST);
    } else {
      marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    }
  }

  marker_array->add_markers()->CopyFrom(marker);

  lead_vehicle_marker_pub_->Publish(marker_array);
}

void DebugTool::EmObstaclesCallback(
    const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg) {
  last_em_obstalces_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  marker_array->add_markers()->CopyFrom(clear_marker);

  // model
  for (auto const& obstacle : msg->em_obstacle()) {
    // ignore lead vehicle
    if (lead_vehicle_ &&
        fabs(lead_vehicle_->prediction_obstacle().perception_obstacle().position().x() -
             obstacle.position().x()) < 0.2 &&
        fabs(lead_vehicle_->prediction_obstacle().perception_obstacle().position().y() -
             obstacle.position().y()) < 0.2) {
      continue;
    }

    visualization_msgs::msg::Marker marker;
    marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      marker.mutable_header()->set_frame_id("local");
    }
    marker.set_ns("object_model");
     if (marker_array->markers_size() == 0) {
       marker.set_id(0);
     } else {
       marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
     }
     marker.set_id(obstacle.id());
    marker.set_type(visualization_msgs::msg::Marker::CUBE);
    marker.set_action(visualization_msgs::msg::Marker::ADD);
    marker.mutable_pose()->mutable_position()->set_x(obstacle.position().x() - x_1_);
    marker.mutable_pose()->mutable_position()->set_y(obstacle.position().y() - y_1_);
    marker.mutable_pose()->mutable_position()->set_z(obstacle.position().z());
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.theta());
    marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker.mutable_scale()->set_x(obstacle.length());  // obstacle.length);
    marker.mutable_scale()->set_y(obstacle.width());   // obstacle.width);
    marker.mutable_scale()->set_z(obstacle.height());
    marker.mutable_color()->set_a(0.2);
    marker.mutable_color()->set_r(1.0);
    marker.mutable_color()->set_g(1.0);
    marker.mutable_color()->set_b(1.0);
    marker_array->add_markers()->CopyFrom(marker);
  }

  // info
  for (auto const& obstacle : msg->em_obstacle()) {
    visualization_msgs::msg::Marker marker;
    marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      marker.mutable_header()->set_frame_id("local");
    }
    marker.set_ns("object_info");
     if (marker_array->markers_size() == 0) {
      marker.set_id(0);
     } else {
       marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
     }
    // marker.set_id(obstacle.id);
    marker.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    marker.set_action(visualization_msgs::msg::Marker::ADD);
    marker.mutable_scale()->set_z(0.6);
    marker.mutable_color()->set_r(1.0);
    marker.mutable_color()->set_g(1.0);
    marker.mutable_color()->set_b(1.0);
    marker.mutable_color()->set_a(0.2);
    marker.mutable_pose()->mutable_position()->set_x(obstacle.position().x() - x_1_);
    marker.mutable_pose()->mutable_position()->set_y(obstacle.position().y() - y_1_);
    marker.mutable_pose()->mutable_position()->set_z(0.0);

    std::stringstream ss;
    ss << std::fixed;
    // if (msg->common_header.version == 99999) {
    //   ss << "t:" << obstacle.tracking_time << " ";
    // }
    ss << "id:" << obstacle.id() << "\n";
    //  << "type:" << ToObsTypeString(obstacle.type)
    //  << " st_type:" << ToObsSubTypeString(obstacle.sub_type) << "\n"
    //  << "x:" << obstacle.position.x << " y:" << obstacle.position.y << "\n"
    //  << "heading:" << obstacle.theta
    //  << " v:" << std::hypot(obstacle.velocity.x, obstacle.velocity.y) <<
    //  "\n";
    marker.set_text(ss.str());

    marker_array->add_markers()->CopyFrom(marker);
  }

  em_object_marker_pub_->Publish(marker_array);
}

void DebugTool::PlanningTrajCallback(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  if (!planning_traj_) {
    planning_traj_ = std::make_unique<planning_msgs::msg::Planning>(*msg);
  } else {
    *planning_traj_ = *msg;
  }
  // publish planning traj debug info
  PublishPlanningDebugInfo();
  PublishPathBoundDebugInfo();
  // publish planning
  PublishPlanningOverlayText();

  // 
  PublishTrackMarker();

  UpdateDynamicModelWithPerfectControl();
}

void DebugTool::UpdateDynamicModelWithPerfectControl() {
  if (!planning_traj_) {
    return;
  }

  double current_time = apollo::os::computing::time::Now();
  const auto& traj_points = planning_traj_->trajectory_point();
  int size = planning_traj_->trajectory_point_size();
  if (size == 0) {
    prev_point_index_ = next_point_index_;
  } else if (size == 1) {
    const auto& point = planning_traj_->trajectory_point(0);
    x_1_plannning_loop_ = point.path_point().x();
    y_1_plannning_loop_ = point.path_point().y();
    theta_1_plannning_loop_ = point.path_point().theta();
    prev_point_index_ = next_point_index_;
  } else {
    for (int i = 0; i < size; i++) {
      next_point_index_ = i;
      if (planning_traj_->trajectory_point(i).relative_time() +
              planning_traj_->common_header().timestamp_sec() >
          current_time) {
        break;
      }
    }

    prev_point_index_ = std::max(0, next_point_index_ - 1);
    prev_point_ = planning_traj_->trajectory_point(prev_point_index_);
    next_point_ = planning_traj_->trajectory_point(next_point_index_);

    if (next_point_index_ == prev_point_index_) {
      x_1_plannning_loop_ = next_point_.path_point().x();
      y_1_plannning_loop_ = next_point_.path_point().y();
      theta_1_plannning_loop_ = next_point_.path_point().theta();
    } else if (current_time >= next_point_.relative_time() + planning_traj_->common_header().timestamp_sec()) {
      x_1_plannning_loop_ = next_point_.path_point().x();
      y_1_plannning_loop_ = next_point_.path_point().y();
      theta_1_plannning_loop_ = next_point_.path_point().theta();
    } else {
      double ratio = (current_time -
                      planning_traj_->common_header().timestamp_sec()) /
                     (next_point_.relative_time() - prev_point_.relative_time());
      x_1_plannning_loop_ =
          deepway::pnc::lerp(prev_point_.path_point().x(), next_point_.path_point().x(), ratio);
      y_1_plannning_loop_ =
          deepway::pnc::lerp(prev_point_.path_point().y(), next_point_.path_point().y(), ratio);
      theta_1_plannning_loop_ = pnc::AngleSlerp(prev_point_.path_point().theta(),
                                 next_point_.path_point().theta(), ratio);
    }
  }
  
  if (control_mode_ == "PERFECT" || control_mode_ == "p") {

    auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
    // display tractor model
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
    marker_array->add_markers()->CopyFrom(clear_marker);

    visualization_msgs::msg::Marker tractor_marker;
    // tractor_marker.header.frame_id = "local";
    tractor_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      tractor_marker.mutable_header()->set_frame_id("local");
    }
    // tractor_marker.header.stamp = this->get_clock()->now();
    tractor_marker.set_ns("tractor");
    if (marker_array->markers_size() == 0) {
      tractor_marker.set_id(0);
    } else {
      //tractor_marker.set_id(marker_array.markers.back().id + 1;
      tractor_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    tractor_marker.set_type(1);
    tractor_marker.set_action(0);
    tractor_marker.mutable_scale()->set_x(tractor_length_);
    tractor_marker.mutable_scale()->set_y(tractor_width_);
    tractor_marker.mutable_scale()->set_z(tractor_height_);
    tractor_marker.mutable_color()->set_b(1);
    tractor_marker.mutable_color()->set_g(1);
    tractor_marker.mutable_color()->set_r(1);
    tractor_marker.mutable_color()->set_a(0.5);

    double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;

    tractor_marker.mutable_pose()->mutable_position()->set_x(x_1_plannning_loop_ + shift_dis * std::cos(theta_1_plannning_loop_));
    tractor_marker.mutable_pose()->mutable_position()->set_y(y_1_plannning_loop_ + shift_dis * std::sin(theta_1_plannning_loop_));
    tractor_marker.mutable_pose()->mutable_position()->set_z(0.0);
    Quaternion temp_qua;

    temp_qua.setRPY(0.0, 0.0, 0.0);
    temp_qua.setRPY(0.0, 0.0, theta_1_plannning_loop_);
    tractor_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    tractor_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    tractor_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    tractor_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker_array->add_markers()->CopyFrom(tractor_marker);

    ego_planning_loop_marker_pub_->Publish(marker_array);
  }

}

void DebugTool::OriginPlanningTrajCallback(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();

  //(1)clear marker
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  //(2)traj marker
  visualization_msgs::msg::Marker traj_marker; 
  traj_marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    traj_marker.mutable_header()->set_frame_id("local");
  }
  traj_marker.set_ns("traj");
  if (debug_marker->markers_size() == 0) {
    traj_marker.set_id(0);
  } else {
    traj_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
  }
  traj_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
  traj_marker.set_action(visualization_msgs::msg::Marker::ADD);
  traj_marker.mutable_scale()->set_x(1.0);
  traj_marker.mutable_scale()->set_y(1.0);
  traj_marker.mutable_color()->set_r(1.0);
  traj_marker.mutable_color()->set_g(0.0);
  traj_marker.mutable_color()->set_b(0.0);
  traj_marker.mutable_color()->set_a(1.0);
  for (int i = 0; i < msg->trajectory_point_size(); i++) {
    geometry_msgs::msg::Point* point = traj_marker.add_points();
    point->set_x(msg->trajectory_point(i).path_point().x() - x_1_);
    point->set_y(msg->trajectory_point(i).path_point().y() - y_1_);
    //traj_marker.points.emplace_back(std::move(point));
    std_msgs::msg::ColorRGBA* color = traj_marker.add_colors();
    static const double max_v_threshold = 28.0;
    static const double min_v_threshold = 0.0;
    double val = std::max(std::min(msg->trajectory_point(i).v(), max_v_threshold),
                          min_v_threshold);
    double rate =
        1.0 - (val - min_v_threshold) / (max_v_threshold - min_v_threshold);
    float r, g, b;
    deepway::pnc::ColorBar::Instance()->GetRGBRate(rate, &r, &g, &b);
    color->set_r(r);
    color->set_g(g);
    color->set_b(b);
    color->set_a(0.5);
    //traj_marker.colors.push_back(std::move(color));
  }
  debug_marker->add_markers()->CopyFrom(traj_marker);

  origin_planning_debug_marker_pub_->Publish(debug_marker);
}

void DebugTool::PsmStateCallback(
    const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg) {
  if (!psm_state_) {
    psm_state_ = std::make_unique<platoon_control_msgs::msg::PlatoonState>(*msg);
  } else {
    *psm_state_ = *msg;
  }
}

void DebugTool::LeadVehLocCallback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  if (!v2v_lead_veh_loc_) {
    v2v_lead_veh_loc_ = std::make_unique<localization_msgs::msg::LocalizeOutput>(*msg);
  } else {
    *v2v_lead_veh_loc_ = *msg;
  }
}

void DebugTool::GenerateChart() {
  plt::backend("TkAgg");
  std::string thread_name = "debug_tool_chart";
  apollo::os::computing::util::SetThreadName(thread_name); 
  while (true) {
    if (!open_debug && !FLAGS_enable_rviz_planning_debug) {
      if (figure_has_opened) {
        plt::close();
        figure_has_opened = false;
      }
      // std::this_thread::yield();
      usleep(1000);
      continue;
    }

    if (!planning_traj_) {
      // std::this_thread::yield();
      usleep(1000);
      continue;
    }

    const auto planning_traj = *planning_traj_;
    const auto& charts = planning_traj.debug().charts();
    int size = charts.size();
    if (size == 0) {
      usleep(1000);
      continue;
    } else {
      if (size <= 4) {
        row_num = size;
        col_num = 1;
      } else if (size == 5 || size == 6) {
        row_num = 3;
        col_num = 2;
      } else if (size == 7 || size == 8) {
        row_num = 4;
        col_num = 2;
      } else if (size == 9) {
        row_num = 3;
        col_num = 3;
      } else {
        row_num = 4;
        if ((size % 4) != 0) {
          col_num = int(size / 4) + 1;
        } else {
          col_num = int(size / 4);
        }
      }
    }

    if (!figure_has_opened) {
      plt::figure_size("Planning Debug Charts", 400 * col_num, 400 * row_num);
      plt::ioff();
      figure_has_opened = true;
    }
    plt::clf();
    plt::figtext(
        0, 0,
        pnc::Time::NowInDateWithSec(planning_traj.common_header().timestamp_sec()));
    for (int i = 0; i < size; i++) {
      plt::subplot(row_num, col_num, i + 1);
      // plt::subplots_adjust({{"hspace", 0.4}});
      plt::title(charts[i].title());
      plt::xlim(charts[i].options().x().min(), charts[i].options().x().max());
      plt::ylim(charts[i].options().y().min(), charts[i].options().y().max());
      if (charts[i].title() == "x-y") {
        plt::axis("equal");
      }
      // plt::axis("square");
      plt::xlabel(charts[i].options().x().label_string());
      plt::ylabel(charts[i].options().y().label_string());
      // lines
      for (const auto& line : charts[i].lines()) {
        std::vector<double> xx, yy;
        for (const auto& point : line.point()) {
          xx.push_back(point.x());
          yy.push_back(point.y());
        }
        auto color = ToColorKeyWord(line.color().r(), line.color().g(), line.color().b());
        auto line_type = ToLineTypeKeyWord(line.line_type());
        plt::plot(xx, yy,
                  {{"color", color},
                   {"linestyle", line_type},
                   {"label", line.label()}});
        if (!line.hide_label_in_legend()) {
          plt::legend();
        }
      }
      // polygons
      for (const auto& polygon : charts[i].polygons()) {
        std::vector<double> xx, yy;
        for (const auto& point : polygon.point()) {
          xx.push_back(point.x());
          yy.push_back(point.y());
        }
        if (!xx.empty()) {
          xx.push_back(xx.front());
          yy.push_back(yy.front());
        }
        auto color =
            ToColorKeyWord(polygon.color().r(), polygon.color().g(), polygon.color().b());
        plt::plot(xx, yy, {{"color", color}, {"label", polygon.label()}});
        if (!polygon.hide_label_in_legend()) {
          plt::legend();
        }
      }
    }

    plt::tight_layout();
    // plt::draw();
    plt::pause(0.000011);
  }
}

void DebugTool::PublishClock() {
  while (true) {
    //auto t = this->get_clock()->now();
    auto t = apollo::os::computing::time::Now();
    double sec = double(msg_->clock().sec()) + double(msg_->clock().nanosec()) / 1.0e9 +
                 (t - real_time_) * sim_rate_;
    msg_->mutable_clock()->set_sec(sec);
    msg_->mutable_clock()->set_nanosec(1.0e9 * (sec - msg_->clock().sec()));
    clock_pub_->Publish(msg_);
    real_time_ = t;
    usleep(1000);
  }
}

std::string DebugTool::ToColorKeyWord(const float r, const float g,
                                      const float b) {
  if (r < 1e-3 && g < 1e-3 && b < 1e-3) {
    return "black";
  }
  if (r > 1e-3) {
    return "red";
  }
  if (g > 1e-3) {
    return "green";
  }
  if (b > 1e-3) {
    return "blue";
  }
  return "black";
}

std::string DebugTool::ToLineTypeKeyWord(const uint val) {
  if (val == 0) {
    return "solid";
  }
  if (val == 1) {
    return "dashed";
  }
  if (val == 2) {
    return "dotted";
  }
  return "solid";
}

void DebugTool::MarkerTimerCallback() {
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  // display tractor model
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  marker_array->add_markers()->CopyFrom(clear_marker);

  visualization_msgs::msg::Marker tractor_marker;
  // tractor_marker.mutable_header()->set_frame_id("local");
  tractor_marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    tractor_marker.mutable_header()->set_frame_id("local");
  }
  // tractor_marker.header.stamp = this->get_clock()->now());
  tractor_marker.set_ns("tractor");
  if (marker_array->markers_size() == 0) {
    tractor_marker.set_id(0);
  } else {
    tractor_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
  }
  tractor_marker.set_type(1);
  tractor_marker.set_action(0);
  tractor_marker.mutable_scale()->set_x(tractor_length_);
  tractor_marker.mutable_scale()->set_y(tractor_width_);
  tractor_marker.mutable_scale()->set_z(tractor_height_);
  tractor_marker.mutable_color()->set_b(0.0);
  tractor_marker.mutable_color()->set_g(0.0);
  tractor_marker.mutable_color()->set_r(1.0);
  tractor_marker.mutable_color()->set_a(0.5);

  double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;
  double tractor_box_center_x = shift_dis;
  double tractor_box_center_y = 0.0;
  if (FLAGS_use_utm_coordinate) {
    tractor_box_center_x = x_1_ + shift_dis * std::cos(theta_1_);
    tractor_box_center_y = y_1_ + shift_dis * std::sin(theta_1_);
  }
  tractor_marker.mutable_pose()->mutable_position()->set_x(tractor_box_center_x - x_1_);
  tractor_marker.mutable_pose()->mutable_position()->set_y(tractor_box_center_y - y_1_);
  // MLOG(DEBUG_TOOL, ERROR) << "ego pose: " << (tractor_box_center_x - x_1_) << ", " << (tractor_box_center_y - y_1_);
  tractor_marker.mutable_pose()->mutable_position()->set_z(0.0);
  Quaternion temp_qua;

  temp_qua.setRPY(0.0, 0.0, 0.0);
  if (FLAGS_use_utm_coordinate) {
    temp_qua.setRPY(0.0, 0.0, theta_1_);
  }
  tractor_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
  tractor_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
  tractor_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
  tractor_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
  marker_array->add_markers()->CopyFrom(tractor_marker);

  // display trailer model
  if (is_trailer_ && pnc::Time::NowInSeconds() - trailer_rec_time_ < 1.0) {
    visualization_msgs::msg::Marker trailer_marker;
    trailer_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      trailer_marker.mutable_header()->set_frame_id("local");
    }
    // trailer_marker.header.stamp = this->get_clock()->now();
    trailer_marker.set_ns("trailer");
    if (marker_array->markers_size() == 0) {
      trailer_marker.set_id(0);
    } else {
      trailer_marker.set_id(marker_array->markers(marker_array->markers_size() - 1).id() + 1);
    }
    trailer_marker.set_type(1);
    trailer_marker.set_action(0);
    trailer_marker.mutable_scale()->set_x(trailer_length_);
    trailer_marker.mutable_scale()->set_y(trailer_width_);
    trailer_marker.mutable_scale()->set_z(trailer_height_);
    trailer_marker.mutable_color()->set_b(1.0);
    trailer_marker.mutable_color()->set_g(1.0);
    trailer_marker.mutable_color()->set_r(1.0);
    trailer_marker.mutable_color()->set_a(0.4);

    // hinge point
    double trailer_angle = trailer_angle_ + theta_1_;

    double hinge_x = 0.0 - tractor_rear_axle_to_hitch_;
    double hinge_y = 0.0;
    if (FLAGS_use_utm_coordinate) {
      hinge_x = x_1_ - tractor_rear_axle_to_hitch_ * std::cos(theta_1_);
      hinge_y = y_1_ - tractor_rear_axle_to_hitch_ * std::sin(theta_1_);
    }
    // trailer point
    double trailer_x = hinge_x - trailer_wheel_base_ * std::cos(trailer_angle);
    double trailer_y = hinge_y - trailer_wheel_base_ * std::sin(trailer_angle);

    shift_dis = (trailer_length_) / 2.0 - trailer_rear_to_back_;
    double trailer_box_center_x =
        trailer_x + shift_dis * std::cos(trailer_angle);
    double trailer_box_center_y =
        trailer_y + shift_dis * std::sin(trailer_angle);
    trailer_marker.mutable_pose()->mutable_position()->set_x(trailer_box_center_x - x_1_);
    trailer_marker.mutable_pose()->mutable_position()->set_y(trailer_box_center_y - y_1_);
    trailer_marker.mutable_pose()->mutable_position()->set_z(0.0);
    temp_qua.setRPY(0.0, 0.0, trailer_angle);
    trailer_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    trailer_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    trailer_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    trailer_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    marker_array->add_markers()->CopyFrom(trailer_marker);
  }

  // marker_array.markers.push_back(hinge_marker);
  ego_marker_pub_->Publish(marker_array);
  // publish overlay text
  PublishChassisOverlayText();
  // publish routing info
  PublishRouting();

  if (!use_rviz_sh_) {
    ClearTimeOutTopicShow();
  }
  
}

void DebugTool::PublishPathBoundDebugInfo() {
  const auto publish_clear_markers = [this]() {
    auto marker_array =
        std::make_shared<visualization_msgs::msg::MarkerArray>();
    visualization_msgs::msg::Marker* clear_marker =
        marker_array->add_markers();
    clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
    path_bound_marker_pub_->Publish(marker_array);
    last_path_bound_timestamp_.store(0.0, std::memory_order_relaxed);
  };

  if (!planning_traj_ || planning_traj_->debug().charts_size() == 0) {
    publish_clear_markers();
    return;
  }

  const auto* x_y_chart = &planning_traj_->debug().charts(0);
  bool has_x_y_chart = false;
  for (const auto& chart : planning_traj_->debug().charts()) {
    if (chart.title() != kPathBoundCartesianChartTitle) {
      continue;
    }
    if (has_x_y_chart) {
      publish_clear_markers();
      return;
    }
    x_y_chart = &chart;
    has_x_y_chart = true;
  }
  if (!has_x_y_chart || x_y_chart->lines_size() == 0) {
    publish_clear_markers();
    return;
  }

  int center_line_index = -1;
  int lane_lower_line_index = -1;
  int obstacle_lower_line_index = -1;
  bool center_line_ambiguous = false;
  for (int i = 0; i < x_y_chart->lines_size(); ++i) {
    const auto& line = x_y_chart->lines(i);
    if (line.label() == kPathBoundCenterLineLabel) {
      if (center_line_index >= 0 || center_line_ambiguous) {
        center_line_index = -1;
        center_line_ambiguous = true;
      } else {
        center_line_index = i;
      }
    } else if (line.label() == kPathBoundLaneLowerLabel) {
      if (lane_lower_line_index >= 0) {
        publish_clear_markers();
        return;
      }
      lane_lower_line_index = i;
    } else if (line.label() == kPathBoundObstacleLowerLabel) {
      if (obstacle_lower_line_index >= 0) {
        publish_clear_markers();
        return;
      }
      obstacle_lower_line_index = i;
    }
  }
  if (center_line_ambiguous) {
    AWARN << "Ambiguous x-y reference center lines; skip reference anchors.";
  }
  if (lane_lower_line_index < 0 || obstacle_lower_line_index < 0 ||
      lane_lower_line_index + 1 >= x_y_chart->lines_size() ||
      obstacle_lower_line_index + 1 >= x_y_chart->lines_size()) {
    publish_clear_markers();
    return;
  }

  const int lane_upper_line_index = lane_lower_line_index + 1;
  const int obstacle_upper_line_index = obstacle_lower_line_index + 1;
  const auto& lane_lower_line = x_y_chart->lines(lane_lower_line_index);
  const auto& lane_upper_line = x_y_chart->lines(lane_upper_line_index);
  const auto& obstacle_lower_line =
      x_y_chart->lines(obstacle_lower_line_index);
  const auto& obstacle_upper_line =
      x_y_chart->lines(obstacle_upper_line_index);
  const int point_count = lane_lower_line.point_size();
  if (point_count < 2 ||
      lane_upper_line.point_size() != point_count ||
      obstacle_lower_line.point_size() != point_count ||
      obstacle_upper_line.point_size() != point_count) {
    AWARN << "Invalid x-y path bound point counts.";
    publish_clear_markers();
    return;
  }

  const int visualized_point_count = std::min(
      point_count, kMaxPathBoundVisualizationPointCount);
  int reference_anchor_point_count = 0;
  if (center_line_index >= 0) {
    reference_anchor_point_count =
        std::min(x_y_chart->lines(center_line_index).point_size(),
                 visualized_point_count);
    if (reference_anchor_point_count == 0) {
      AWARN << "Empty x-y reference center line; skip reference anchors.";
      center_line_index = -1;
    }
  } else if (!center_line_ambiguous) {
    AWARN << "Missing x-y reference center line; skip reference anchors.";
  }

  if (planning_traj_->path_point_size() == 0) {
    AWARN << "Missing planning path point for path bound visualization.";
    publish_clear_markers();
    return;
  }
  const auto& ego_path_point = planning_traj_->path_point(0);
  if (!std::isfinite(ego_path_point.x()) ||
      !std::isfinite(ego_path_point.y()) ||
      !std::isfinite(ego_path_point.theta())) {
    AWARN << "Invalid planning path point for path bound visualization.";
    publish_clear_markers();
    return;
  }
  const double ego_x = ego_path_point.x();
  const double ego_y = ego_path_point.y();
  const double cos_ego_theta = std::cos(ego_path_point.theta());
  const double sin_ego_theta = std::sin(ego_path_point.theta());

  const double planning_timestamp =
      planning_traj_->common_header().timestamp_sec();
  if (!std::isfinite(planning_timestamp) || planning_timestamp <= 0.0) {
    AWARN << "Invalid planning timestamp for path bound visualization.";
    publish_clear_markers();
    return;
  }

  const double last_path_bound_timestamp =
      last_path_bound_timestamp_.load(std::memory_order_relaxed);
  const bool is_new_playback_cycle =
      last_path_bound_timestamp <= 0.0 ||
      planning_timestamp + kPathBoundTimestampRollbackTolerance <
          last_path_bound_timestamp;
  if (is_new_playback_cycle) {
    publish_clear_markers();
  }
  last_path_bound_timestamp_.store(
      planning_timestamp, std::memory_order_relaxed);

  const double stamp_sec = std::floor(planning_timestamp);
  const int32_t marker_stamp_sec = static_cast<int32_t>(stamp_sec);
  const uint32_t marker_stamp_nanosec = static_cast<uint32_t>(std::min(
      999999999.0,
      std::max(0.0, (planning_timestamp - stamp_sec) * 1e9)));

  const auto initialize_marker =
      [this, marker_stamp_sec, marker_stamp_nanosec](
          visualization_msgs::msg::Marker* const marker,
          const std::string& marker_namespace, const int marker_id,
          const int marker_type, const double r, const double g,
          const double b, const double marker_size, const int reserve_count) {
    marker->mutable_header()->set_frame_id(
        FLAGS_use_utm_coordinate ? "local" : "vehicle");
    if (!FLAGS_use_utm_coordinate) {
      marker->mutable_header()->mutable_stamp()->set_sec(marker_stamp_sec);
      marker->mutable_header()->mutable_stamp()->set_nanosec(
          marker_stamp_nanosec);
    }
    marker->set_ns(marker_namespace);
    marker->set_id(marker_id);
    marker->set_type(marker_type);
    marker->set_action(visualization_msgs::msg::Marker::ADD);
    marker->mutable_pose()->mutable_orientation()->set_w(1.0);
    marker->mutable_scale()->set_x(marker_size);
    if (marker_type == visualization_msgs::msg::Marker::SPHERE_LIST) {
      marker->mutable_scale()->set_y(marker_size);
      marker->mutable_scale()->set_z(marker_size);
    }
    marker->mutable_color()->set_r(r);
    marker->mutable_color()->set_g(g);
    marker->mutable_color()->set_b(b);
    marker->mutable_color()->set_a(1.0);
    marker->mutable_points()->Reserve(reserve_count);
  };

  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();
  auto* markers = marker_array->mutable_markers();
  markers->Reserve(5);
  constexpr int kLaneLeftMarkerIndex = 0;
  constexpr int kLaneRightMarkerIndex = 1;
  constexpr int kObstacleLeftMarkerIndex = 2;
  constexpr int kObstacleRightMarkerIndex = 3;
  constexpr int kReferenceAnchorMarkerIndex = 4;
  marker_array->add_markers();
  marker_array->add_markers();
  marker_array->add_markers();
  marker_array->add_markers();
  marker_array->add_markers();

  // The current x-y chart writes lower/right first, then upper/left.
  auto* lane_left_marker =
      marker_array->mutable_markers(kLaneLeftMarkerIndex);
  initialize_marker(
      lane_left_marker, "path_bound_lane_left", 1,
      visualization_msgs::msg::Marker::LINE_STRIP, 0.0, 0.60, 1.0,
      kPathBoundLaneLineWidth, visualized_point_count);
  auto* lane_right_marker =
      marker_array->mutable_markers(kLaneRightMarkerIndex);
  initialize_marker(
      lane_right_marker, "path_bound_lane_right", 2,
      visualization_msgs::msg::Marker::LINE_STRIP, 0.0, 0.60, 1.0,
      kPathBoundLaneLineWidth, visualized_point_count);
  auto* obstacle_left_marker =
      marker_array->mutable_markers(kObstacleLeftMarkerIndex);
  initialize_marker(
      obstacle_left_marker, "path_bound_obstacle_left", 3,
      visualization_msgs::msg::Marker::LINE_STRIP, 1.0, 0.0, 0.0,
      kPathBoundObstacleLineWidth, visualized_point_count);
  auto* obstacle_right_marker =
      marker_array->mutable_markers(kObstacleRightMarkerIndex);
  initialize_marker(
      obstacle_right_marker, "path_bound_obstacle_right", 4,
      visualization_msgs::msg::Marker::LINE_STRIP, 1.0, 0.0, 0.0,
      kPathBoundObstacleLineWidth, visualized_point_count);

  auto* reference_anchor_marker =
      marker_array->mutable_markers(kReferenceAnchorMarkerIndex);
  initialize_marker(
      reference_anchor_marker, "path_bound_reference_anchor", 5,
      visualization_msgs::msg::Marker::SPHERE_LIST, 1.0, 0.0, 1.0,
      kPathBoundReferenceAnchorDiameter, reference_anchor_point_count);
  bool reference_anchor_active = center_line_index >= 0;
  if (!reference_anchor_active) {
    reference_anchor_marker->set_action(
        visualization_msgs::msg::Marker::DELETE);
  }

  const auto append_transformed_point =
      [this, ego_x, ego_y, cos_ego_theta, sin_ego_theta](
          const auto& point, const double marker_height,
          visualization_msgs::msg::Marker* const marker) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
      return false;
    }
    geometry_msgs::msg::Point* marker_point = marker->add_points();
    if (FLAGS_use_utm_coordinate) {
      marker_point->set_x(point.x() - x_1_);
      marker_point->set_y(point.y() - y_1_);
    } else {
      const double dx = point.x() - ego_x;
      const double dy = point.y() - ego_y;
      marker_point->set_x(cos_ego_theta * dx + sin_ego_theta * dy);
      marker_point->set_y(-sin_ego_theta * dx + cos_ego_theta * dy);
    }
    marker_point->set_z(marker_height);
    return true;
  };

  for (int i = 0; i < visualized_point_count; ++i) {
    const bool valid_bounds =
        append_transformed_point(lane_upper_line.point(i),
                                 kPathBoundLaneHeight, lane_left_marker) &&
        append_transformed_point(lane_lower_line.point(i),
                                 kPathBoundLaneHeight, lane_right_marker) &&
        append_transformed_point(obstacle_upper_line.point(i),
                                 kPathBoundObstacleHeight,
                                 obstacle_left_marker) &&
        append_transformed_point(obstacle_lower_line.point(i),
                                 kPathBoundObstacleHeight,
                                 obstacle_right_marker);
    if (!valid_bounds) {
      AWARN << "Invalid x-y path bound point.";
      publish_clear_markers();
      return;
    }
    if (reference_anchor_active &&
        i < reference_anchor_point_count &&
        !append_transformed_point(
            x_y_chart->lines(center_line_index).point(i),
                                  kPathBoundReferenceAnchorHeight,
                                  reference_anchor_marker)) {
      AWARN << "Invalid x-y reference center line point; skip path bound "
               "reference anchors.";
      reference_anchor_marker->clear_points();
      reference_anchor_marker->set_action(
          visualization_msgs::msg::Marker::DELETE);
      reference_anchor_active = false;
    }
  }
  path_bound_marker_pub_->Publish(marker_array);
}

void DebugTool::PublishPlanningDebugInfo() {
  if (!planning_traj_) {
    return;
  }
  last_planning_timestamp_.store(planning_traj_->common_header().timestamp_sec(), std::memory_order_relaxed);

  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();

  //(1)clear marker
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  //(2.2)path marker — discrete points with cyan-to-magenta gradient
  visualization_msgs::msg::Marker path_marker;
  path_marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    path_marker.mutable_header()->set_frame_id("local");
  }
  path_marker.set_ns("path");
  if (debug_marker->markers_size() == 0) {
    path_marker.set_id(0);
  } else {
    path_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
  }
  path_marker.set_type(visualization_msgs::msg::Marker::SPHERE_LIST);
  path_marker.set_action(visualization_msgs::msg::Marker::ADD);
  path_marker.mutable_scale()->set_x(0.35);
  path_marker.mutable_scale()->set_y(0.35);
  path_marker.mutable_scale()->set_z(0.35);
  path_marker.mutable_color()->set_a(1.0);
  {
    const int total = planning_traj_->path_point_size();
    const int step = std::max(1, total / 120);  // keep ~120 points max
    for (int i = 0; i < total; i += step) {
      geometry_msgs::msg::Point* point = path_marker.add_points();
      point->set_x(planning_traj_->path_point(i).x() - x_1_);
      point->set_y(planning_traj_->path_point(i).y() - y_1_);
      //path_marker.points.emplace_back(std::move(point));
      // cyan (#00FFFF) → magenta (#FF00FF) gradient
      std_msgs::msg::ColorRGBA* color = path_marker.add_colors();
      double ratio = static_cast<double>(i) / std::max(1, total - 1);
      color->set_r(ratio);          // 0 → 1
      color->set_g(1.0 - ratio);    // 1 → 0
      color->set_b(1.0);            // always 1
      color->set_a(0.850);
      //path_marker.colors.push_back(std::move(color));
    }
  }
  debug_marker->add_markers()->CopyFrom(path_marker);

  //(2)traj marker
  visualization_msgs::msg::Marker traj_marker;
  traj_marker.mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    traj_marker.mutable_header()->set_frame_id("local");
  }
  traj_marker.set_ns("traj");
  if (debug_marker->markers_size() == 0) {
    traj_marker.set_id(0);
  } else {
    traj_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
  }
  traj_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
  traj_marker.set_action(visualization_msgs::msg::Marker::ADD);
  traj_marker.mutable_scale()->set_x(1.5);
  traj_marker.mutable_scale()->set_y(1.5);
  traj_marker.mutable_color()->set_r(1.0);
  traj_marker.mutable_color()->set_g(0.0);
  traj_marker.mutable_color()->set_b(0.0);
  traj_marker.mutable_color()->set_a(1.0);
  traj_marker.mutable_pose()->mutable_orientation()->set_w(1.0);
  for (int i = 0; i < planning_traj_->trajectory_point_size(); i++) {
    geometry_msgs::msg::Point* point = traj_marker.add_points();
    point->set_x(planning_traj_->trajectory_point(i).path_point().x() - x_1_);
    point->set_y(planning_traj_->trajectory_point(i).path_point().y() - y_1_);
    // MLOG(DEBUG_TOOL, ERROR) << "planning traj: " << point->x() << ", " << point->y();
    //traj_marker.points.emplace_back(std::move(point));
    std_msgs::msg::ColorRGBA* color = traj_marker.add_colors();
    static const double max_v_threshold = 28.0;
    static const double min_v_threshold = 0.0;
    double val = std::max(
        std::min(planning_traj_->trajectory_point(i).v(), max_v_threshold),
        min_v_threshold);
    double rate =
        1.0 - (val - min_v_threshold) / (max_v_threshold - min_v_threshold);
    float r, g, b;
    deepway::pnc::ColorBar::Instance()->GetRGBRate(rate, &r, &g, &b);
    color->set_r(r);
    color->set_g(g);
    color->set_b(b);
    color->set_a(0.5);
    //traj_marker.colors.push_back(std::move(color));
  }
  debug_marker->add_markers()->CopyFrom(traj_marker);

  //(3)parking space polygon marker
  if (planning_traj_->parking_space().id() >= 0) {
    visualization_msgs::msg::Marker parking_marker;
    parking_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      parking_marker.mutable_header()->set_frame_id("local");
    }
    parking_marker.set_ns("parking_space");
    if (debug_marker->markers_size() == 0) {
      parking_marker.set_id(0);
    } else {
      parking_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    parking_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    parking_marker.set_action(visualization_msgs::msg::Marker::ADD);
    parking_marker.mutable_scale()->set_x(0.3);
    parking_marker.mutable_scale()->set_y(0.3);
    parking_marker.mutable_scale()->set_z(0.3);
    parking_marker.mutable_color()->set_b(0.3);
    parking_marker.mutable_color()->set_g(1.0);
    parking_marker.mutable_color()->set_r(0.3);
    parking_marker.mutable_color()->set_a(0.5);

    for (int i = 0; i < planning_traj_->parking_space().polygon_size(); i++) {
      geometry_msgs::msg::Point* point = parking_marker.add_points();
      point->set_x(planning_traj_->parking_space().polygon(i).x() - x_1_);
      point->set_y(planning_traj_->parking_space().polygon(i).y() - y_1_);
      //parking_marker.points.emplace_back(std::move(point));
    }
    if (!parking_marker.points_size() == 0) {
      //parking_marker.points.emplace_back(parking_marker.points.front());
      parking_marker.add_points()->CopyFrom(parking_marker.points(0));
    }

    debug_marker->add_markers()->CopyFrom(parking_marker);
  }

  //(4)virtual wall
  for (const auto& obs_decision : planning_traj_->obstalce_decision()) {
    // virtual wall
    visualization_msgs::msg::Marker wall_marker;
    wall_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      wall_marker.mutable_header()->set_frame_id("local");
    }
    wall_marker.set_ns("virtual_wall");
    if (debug_marker->markers_size() == 0) {
      wall_marker.set_id(0);
    } else {
      wall_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    wall_marker.set_type(visualization_msgs::msg::Marker::CUBE);
    wall_marker.set_action(visualization_msgs::msg::Marker::ADD);
    wall_marker.mutable_pose()->mutable_position()->set_x(obs_decision.fence_point().x() - x_1_);
    wall_marker.mutable_pose()->mutable_position()->set_y(obs_decision.fence_point().y() - y_1_);
    wall_marker.mutable_pose()->mutable_position()->set_z(obs_decision.fence_point().z());
    Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obs_decision.fence_heading());
    wall_marker.mutable_pose()->mutable_orientation()->set_x(temp_qua.x());
    wall_marker.mutable_pose()->mutable_orientation()->set_y(temp_qua.y());
    wall_marker.mutable_pose()->mutable_orientation()->set_z(temp_qua.z());
    wall_marker.mutable_pose()->mutable_orientation()->set_w(temp_qua.w());
    wall_marker.mutable_scale()->set_x(0.2);
    wall_marker.mutable_scale()->set_y(6);
    wall_marker.mutable_scale()->set_z(4);
    wall_marker.mutable_color()->set_a(0.4);
    if (obs_decision.decision_type() == 0) {
      // IGNORE
      wall_marker.mutable_color()->set_r(1.0);
      wall_marker.mutable_color()->set_g(0.0);
      wall_marker.mutable_color()->set_b(1.0);
    } else if (obs_decision.decision_type() == 1) {
      // STOP
      wall_marker.mutable_color()->set_r(1.0);
      wall_marker.mutable_color()->set_g(0.0);
      wall_marker.mutable_color()->set_b(0.0);
    } else if (obs_decision.decision_type() == 2) {
      // FOLLOW
      wall_marker.mutable_color()->set_r(0.0);
      wall_marker.mutable_color()->set_g(1.0);
      wall_marker.mutable_color()->set_b(0.0);
    } else if (obs_decision.decision_type() == 3) {
      // YIELD
      wall_marker.mutable_color()->set_r(1.0);
      wall_marker.mutable_color()->set_g(0.0);
      wall_marker.mutable_color()->set_b(0.0);
    } else if (obs_decision.decision_type() == 4) {
      // OVERTAKE
      wall_marker.mutable_color()->set_r(1.0);
      wall_marker.mutable_color()->set_g(1.0);
      wall_marker.mutable_color()->set_b(0.0);
    } else if (obs_decision.decision_type() == 5) {
      // NUDGE
      wall_marker.mutable_color()->set_r(0.0);
      wall_marker.mutable_color()->set_g(1.0);
      wall_marker.mutable_color()->set_b(1.0);
    } else {
      wall_marker.mutable_color()->set_r(0.0);
      wall_marker.mutable_color()->set_g(0.0);
      wall_marker.mutable_color()->set_b(1.0);
    }
    debug_marker->add_markers()->CopyFrom(wall_marker);

    // info
    visualization_msgs::msg::Marker info_text;
    info_text.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      info_text.mutable_header()->set_frame_id("local");
    }
    info_text.set_ns("virtual_wall_info");
    if (debug_marker->markers_size() == 0) {
      info_text.set_id(0);
    } else {
      info_text.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    info_text.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    info_text.set_action(visualization_msgs::msg::Marker::ADD);
    info_text.mutable_scale()->set_x(0.1);
    info_text.mutable_scale()->set_y(1);
    info_text.mutable_scale()->set_z(1);
    info_text.mutable_color()->set_r(1.0);
    info_text.mutable_color()->set_g(1.0);
    info_text.mutable_color()->set_b(1.0);
    info_text.mutable_color()->set_a(0.4);
    info_text.mutable_pose()->mutable_position()->set_x(obs_decision.fence_point().x() - x_1_);
    info_text.mutable_pose()->mutable_position()->set_y(obs_decision.fence_point().y() - 1.8 - y_1_);
    info_text.mutable_pose()->mutable_position()->set_z(obs_decision.fence_point().z());
    std::string decision_info = "";
    if (obs_decision.decision_type() == 0) {
      decision_info = "IGNORE";
    } else if (obs_decision.decision_type() == 1) {
      decision_info = "STOP";
    } else if (obs_decision.decision_type() == 2) {
      decision_info = "FOLLOW";
    } else if (obs_decision.decision_type() == 3) {
      decision_info = "YIELD";
    } else if (obs_decision.decision_type() == 4) {
      decision_info = "OVERTAKE";
    } else if (obs_decision.decision_type() == 5) {
      decision_info = "NUDGE";
    } else {
      decision_info = "UNKNOWN";
    }
    info_text.set_text(decision_info);
    debug_marker->add_markers()->CopyFrom(info_text);

    visualization_msgs::msg::Marker info_text_1;
    info_text_1.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      info_text_1.mutable_header()->set_frame_id("local");
    }
    info_text_1.set_ns("virtual_wall_info");
    if (debug_marker->markers_size() == 0) {
      info_text_1.set_id(0);
    } else {
      info_text_1.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    info_text_1.set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    info_text_1.set_action(visualization_msgs::msg::Marker::ADD);
    info_text_1.mutable_scale()->set_x(0.1);
    info_text_1.mutable_scale()->set_y(0.2);
    info_text_1.mutable_scale()->set_z(0.2);
    info_text_1.mutable_color()->set_r(1.0);
    info_text_1.mutable_color()->set_g(1.0);
    info_text_1.mutable_color()->set_b(1.0);
    info_text_1.mutable_color()->set_a(0.4);
    info_text_1.mutable_pose()->mutable_position()->set_x(obs_decision.fence_point().x() - x_1_);
    info_text_1.mutable_pose()->mutable_position()->set_y(obs_decision.fence_point().y() - 2.4 - y_1_);
    info_text_1.mutable_pose()->mutable_position()->set_z(obs_decision.fence_point().z());
    std::stringstream ss;
    ss << std::fixed;
    ss << decision_info << "_x:" << obs_decision.fence_point().x() << "\n"
       << decision_info << "_y:" << obs_decision.fence_point().y() << "\n"
       << "id:" << obs_decision.id() << "\n";
    info_text_1.set_text(ss.str());
    debug_marker->add_markers()->CopyFrom(info_text_1);
  }

  planning_debug_marker_pub_->Publish(debug_marker);
}

void DebugTool::PublishPlanningOverlayText() {
  if (!planning_traj_) {
    return;
  }
  // planning overlay
  bool is_platoon = planning_traj_->pattern_type() == planning_msgs::msg::Planning::PLATOONING;
  std::string platoon_mode = "";
  if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::FOLLOW_MODE) {
    platoon_mode = "FOLLOW_MODE";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::AUTONOMY_MODE) {
    platoon_mode = "AUTONOMY_MODE";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::EMERGENCY_MODE) {
    platoon_mode = "EMERGENCY_MODE";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::TAIL_JOINING) {
    platoon_mode = "TAIL_JOINING";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::MID_JOINING) {
    platoon_mode = "MID_JOINING";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::EXTERNAL_JOINING) {
    platoon_mode = "EXTERNAL_JOINING";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::TAIL_DEPARTURE) {
    platoon_mode = "TAIL_DEPARTURE";
  } else if (planning_traj_->platooning_mode() == planning_msgs::msg::Planning::MID_DEPARTURE) {
    platoon_mode = "MID_DEPARTURE";
  }

  std::string ipts_func_mode = "";
  if (planning_traj_->ipts_function_mode() == planning_msgs::msg::Planning::IPTS_NULL_MODE) {
    ipts_func_mode = "NULL";
  } else if (planning_traj_->ipts_function_mode() == planning_msgs::msg::Planning::IPTS_LANE_CRUISE_MODE) {
    ipts_func_mode = "LANE_CRUISE";
  } else if (planning_traj_->ipts_function_mode() == planning_msgs::msg::Planning::IPTS_PLATOON_FOLLOW_MODE) {
    ipts_func_mode = "PLATOON_FOLLOW";
  } else if (planning_traj_->ipts_function_mode() == planning_msgs::msg::Planning::IPTS_VEHICLE_FOLLOW_MODE) {
    ipts_func_mode = "VEHICLE_FOLLOW";
  } else if (planning_traj_->ipts_function_mode() == planning_msgs::msg::Planning::IPTS_MRC_MODE) {
    ipts_func_mode = "MRC";
  } 

  auto planning_ov_msg = std::make_shared<rviz_overlay_msgs::msg::OverlayText>();
  std::stringstream planning_ss;
  planning_ss << "IPTS_function_mode: " << ipts_func_mode << "\n";
  planning_ss << "Planning: " 
              << (is_platoon ? "Platoon - " : "Autonomy ") 
              << (is_platoon ? platoon_mode : "")
              << "\n";
  planning_ss << "timestamp: "
              << pnc::Time::NowInDateWithSec(planning_traj_->common_header().timestamp_sec())
              << " (pub delay: "
              << std::fixed << std::setprecision(0)
              << ((pnc::Time::NowInSeconds() - planning_traj_->common_header().timestamp_sec()) * 1000)
              << "ms)"
              << "\n";
  if (is_platoon) {
    planning_ss
      << std::fixed << std::setprecision(1)
      << "THW: "
      << planning_traj_->join_platoon_status().time_headway() << "s , "
      << "speed diff: "
      << planning_traj_->join_platoon_status().speed_difference() << "kph , "
      << "inter dist: "
      << planning_traj_->join_platoon_status().front_bumper_distance() << "m \n"
      << (planning_traj_->join_platoon_status().is_in_same_lane() ? "In Same Lane" : "Not In Same Lane")
      << " , "
      << (planning_traj_->join_platoon_status().has_blocking_obstacles() ? "Blocked" : "Not Blocked")
      << "\n";
  }

  if (planning_traj_) {
    planning_ss << "scenario_type: ";
    if (planning_traj_->scenario_type() ==
        planning_msgs::msg::Planning::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::RAMP) {
      planning_ss << "RAMP";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER) {
      planning_ss << "EMERGENCY_PULL_OVER";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::EMERGENCY_STOP) {
      planning_ss << "EMERGENCY_STOP";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::PLATOON) {
      planning_ss << "PLATOON";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::VEHICLE_FOLLOW) {
      planning_ss << "VEHICLE_FOLLOW";
    } else if (planning_traj_->scenario_type() ==
               planning_msgs::msg::Planning::PLATOON_TOLL_GATE) {
      planning_ss << "PLATOON_TOLL_GATE";
    }
    planning_ss << "\n";

    planning_ss << "stage_type: ";
    if (planning_traj_->stage_type() == planning_msgs::msg::Planning::NO_STAGE) {
      planning_ss << "NO_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE) {
      planning_ss << "LANE_FOLLOW_DEFAULT_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::RAMP_DEFAULT_STAGE) {
      planning_ss << "RAMP_DEFAULT_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_LANE_CHANGE) {
      planning_ss << "EMERGENCY_PULL_OVER_LANE_CHANGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_SLOW_DOWN) {
      planning_ss << "EMERGENCY_PULL_OVER_SLOW_DOWN";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_APPROACH) {
      planning_ss << "EMERGENCY_PULL_OVER_APPROACH";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_STANDBY) {
      planning_ss << "EMERGENCY_PULL_OVER_STANDBY";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_RECENTER) {
      planning_ss << "EMERGENCY_STOP_RECENTER";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_APPROACH) {
      planning_ss << "EMERGENCY_STOP_APPROACH";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_STANDBY) {
      planning_ss << "EMERGENCY_STOP_STANDBY";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::PLATOON_FOLLOW_STAGE) {
      planning_ss << "PLATOON_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::PLATOON_AUTONOMOUS_FOLLOW_STAGE) {
      planning_ss << "PLATOON_AUTONOMOUS_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::VEHICLE_FOLLOW_STAGE) {
      planning_ss << "VEHICLE_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::TOLL_GATE_STOP_STAGE) {
      planning_ss << "TOLL_GATE_STOP_STAGE";
    } else if (planning_traj_->stage_type() ==
               planning_msgs::msg::Planning::TOLL_GATE_CREEP_STAGE) {
      planning_ss << "TOLL_GATE_CREEP_STAGE";
    }
    planning_ss << "\n";

    planning_ss << "trajectory_type: ";
    if (planning_traj_->trajectory_type() ==
        planning_msgs::msg::Planning::NORMAL) {
      planning_ss << "NORMAL";
    } else if (planning_traj_->trajectory_type() ==
               planning_msgs::msg::Planning::PATH_FALLBACK) {
      planning_ss << "PATH_FALLBACK";
    } else if (planning_traj_->trajectory_type() ==
               planning_msgs::msg::Planning::SPEED_FALLBACK) {
      planning_ss << "SPEED_FALLBACK";
    } else if (planning_traj_->trajectory_type() ==
               planning_msgs::msg::Planning::TRAJECTORY_FALLBACK) {
      planning_ss << "TRAJECTORY_FALLBACK";
    }
    planning_ss << "\n";

    planning_ss << "target_lane_id: " << planning_traj_->target_lane_id()
                << ",   "
                << "ego lane_id: " << planning_traj_->lane_id() << "\n"
                << "is_replan: "
                << (planning_traj_->is_replan() ? "true" : "false") << ",    "
                << planning_traj_->replan_reason() << "\n";
    // << "total_path_length: " << planning_traj_->total_path_length
    // << "\n"
    // << "total_path_time: " << planning_traj_->total_path_time;
    // planning_ss << "\n";
    planning_ss << "lat_shift id: " << planning_traj_->lateral_shift_obstacle().id()
                << " dir: "
                << (planning_traj_->lateral_shift_obstacle().direction() == 0
                        ? "NONE"
                        : (planning_traj_->lateral_shift_obstacle().direction() == 1
                               ? "LEFT"
                               : "RIGHT"))
                << "  dis: " << std::fixed << std::setprecision(2)
                << planning_traj_->lateral_shift_obstacle().distance();
    planning_ss << "\n";

    planning_ss << "lane_change status: ";
    if (planning_traj_->lane_change_status().status() ==
        planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    } else if (planning_traj_->lane_change_status().status() ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE) {
      planning_ss << "LANE_CHANGE_PREPARE";
    } else if (planning_traj_->lane_change_status().status() ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE) {
      planning_ss << "LANE_CHANGE";
    }
    planning_ss << " path_id: " << planning_traj_->lane_change_status().path_id();
    planning_ss << "\n";

    planning_ss << "lane_borrow_status: ";
    if (planning_traj_->lane_borrow_status().side_pass_direction() ==
        planning_msgs::msg::LaneBorrowStatus::NONE) {
      planning_ss << "NONE";
    } else if (planning_traj_->lane_borrow_status().side_pass_direction() ==
               planning_msgs::msg::LaneBorrowStatus::LEFT_BORROW) {
      planning_ss << "LEFT";
    } else if (planning_traj_->lane_borrow_status().side_pass_direction() ==
               planning_msgs::msg::LaneBorrowStatus::RIGHT_BORROW) {
      planning_ss << "RIGHT";
    }
    planning_ss << ", Nudge Obtacle: ";
    planning_ss << planning_traj_->lane_borrow_status().front_static_obstacle_id();
    planning_ss << "\n";

    planning_ss << "turn_signal: ";
    if (planning_traj_->turn_signal() ==
        common_msgs::msg::VehicleSignal::TURN_NONE) {
      planning_ss << "TURN_NONE";
    } else if (planning_traj_->turn_signal() ==
               common_msgs::msg::VehicleSignal::TURN_LEFT) {
      planning_ss << "TURN_LEFT";
    } else if (planning_traj_->turn_signal() ==
               common_msgs::msg::VehicleSignal::TURN_RIGHT) {
      planning_ss << "TURN_RIGHT";
    }
    planning_ss << ",    ";
    planning_ss << "emergency_light: ";
    if (planning_traj_->emergency_light() == true) {
      planning_ss << "TRUE";
    } else {
      planning_ss << "FALSE";
    }
    planning_ss << "\n";
    planning_ss << "epb_request: ";
    if (planning_traj_->epb_request() == true) {
      planning_ss << "TRUE";
    } else if (planning_traj_->epb_request() == 2) {
      planning_ss << "FALSE";
    } else {
      planning_ss << "FALSE";
    }
    planning_ss << "\n";
    planning_ss << std::setprecision(2)
                << "target_speed: " << planning_traj_->target_speed() << " ("
                << std::fixed << std::setprecision(0) << planning_traj_->target_speed() * 3.6
                << "km/h)"
                << " limit_speed: " << max_speed_limit_ << " km/h";
    planning_ss << "\n";

    double thw = 2.8;
    double safe_distance = 10.0;
    double vechile_speed = 0.0;
    if (localization_) {
      vechile_speed =
          localization_->local_localize_result().velocity_in_vehicle().x();
    }
    if (!planning_traj_->obstalce_decision_size() == 0) {
      const auto& obs_decision = planning_traj_->obstalce_decision(0);
      double distance = 0.0;
      planning_ss << "target_obs_id: " << obs_decision.id() << ", ";
      if (obs_decision.decision_type() == 0) {
        // IGNORE
        distance =
            obs_decision.fence_point().x() + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: ignore";
      } else if (obs_decision.decision_type() == 1) {
        // STOP
        distance = obs_decision.fence_point().x() + safe_distance;
        planning_ss << "x: " << distance << ", "
                    << "type: stop";
      } else if (obs_decision.decision_type() == 2) {
        // FOLLOW
        distance =
            obs_decision.fence_point().x() + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: follow";
      } else if (obs_decision.decision_type() == 3) {
        // YIELD
        distance =
            obs_decision.fence_point().x() + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: yield";
      } else if (obs_decision.decision_type() == 4) {
        // OVERTAKE
        distance =
            obs_decision.fence_point().x() - (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: overtake";
      } else if (obs_decision.decision_type() == 5) {
        // NUDGE
        distance =
            obs_decision.fence_point().x() + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: nudge";
      } else {
        distance =
            obs_decision.fence_point().x() + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: ignore";
      }
    } else {
      planning_ss << "target_obstacle id: "
                  << "None"
                  << ", "
                  << "x: "
                  << "None"
                  << ", ";
      planning_ss << "type: None";
    }
    planning_ss << "\n";

    planning_ss << "Version: " << planning_traj_->common_header().version();
    planning_ss << "\n";

    planning_ss << "error_code: "
                << deepway::planning::Alarm::Instance()->ErrorTypeString(
                       static_cast<uint64_t>(planning_traj_->error_code()));
    planning_ss << "\n";
  }

  planning_ov_msg->set_text(planning_ss.str());
  planning_ov_msg->mutable_fg_color()->set_a(1.0);
  planning_ov_msg->mutable_fg_color()->set_r(0.96f);
  planning_ov_msg->mutable_fg_color()->set_g(0.22f);
  planning_ov_msg->mutable_fg_color()->set_b(0.06f);
  planning_ov_msg->set_width(200);
  planning_ov_msg->set_height(40);
  planning_ov_msg->set_text_size(13);
  planning_overlay_pub_->Publish(planning_ov_msg);
}

void DebugTool::PublishChassisOverlayText() {
  // chassis overlay
  auto chassis_ov_msg = std::make_shared<rviz_overlay_msgs::msg::OverlayText>();
  std::stringstream chassis_ss;
  chassis_ss << "Localization:" << "\n";
  // chassis_ss << std::fixed;
  // chassis_ss << "control_mode: " << control_mode_ << "\n"
  //            << "use_trailer: " << (is_trailer_ ? "True" : "False") << "\n";
  // if (is_trailer_) {
  //   chassis_ss << "trailer_angle: " << trailer_angle_ << "\n";
  // }
  // chassis_ss << "publish_clock: " << (publish_clock_ ? "True" : "False")
  //            << "\n";
  if (localization_) {
    chassis_ss
        << "timestamp: "
        << pnc::Time::NowInDateWithSec(localization_->common_header().timestamp_sec())
        << "\n"
        << " (pub delay: " 
        << std::fixed << std::setprecision(0)
        << ((pnc::Time::NowInSeconds() - localization_->common_header().timestamp_sec()) * 1000)
        << "ms)"
        << "\n"
        << "lane_id: "
        << localization_->global_localize_result().lane_level().lane_id() << "\n"
        << std::fixed << std::setprecision(6)
        << "lon: "
        << localization_->global_localize_result().global_level().longitude() << ", "
        << "lat: "
        << localization_->global_localize_result().global_level().latitude() << "\n"
        << std::fixed << std::setprecision(2)
        << "local ( " 
        << localization_->local_localize_result().position().x()  << ", "
        << localization_->local_localize_result().position().y() << ", "
        << localization_->local_localize_result().euler_ypr().x() << " )" << "\n"
        << "UTM ( " 
        << localization_->global_localize_result().global_level().mercator_x() << ", "
        << localization_->global_localize_result().global_level().mercator_y() << ", "
        << (localization_->global_localize_result().global_level().yaw() + M_PI_2) << " )"  << "\n"
        << "global state: "
        << int(localization_->global_localize_state()) << "\n"
        << "prediction error_code: " << (int)prediction_error_code_ << "\n"
        << std::fixed << std::setprecision(2)
        << "v: " << localization_->local_localize_result().velocity_in_vehicle().x()
        << " m/s ("
        << std::fixed << std::setprecision(0)
        << localization_->local_localize_result().velocity_in_vehicle().x() * 3.6
        << " km/h)"
        << std::fixed << std::setprecision(2)
        << ", a: " << localization_->local_localize_result().linear_acceleration_in_vehicle().x()
        << " m/s2 \n";
  }
  // if (chassis_info_) {
  //   chassis_ss 
  //       << std::fixed << std::setprecision(2)
  //       << ", a: " << chassis_info_->acceleration() << " m/s2 \n";
  // }

  if (vehicle_body_) {
    chassis_ss << "trailer status: "
               << (vehicle_body_->is_trailer_jointed() ? "jointed" : "no jointed") << "\n";
    chassis_ss << "HNP status: " << int(vehicle_body_->hnp_work_status()) << "\n";
    
    std::string ipts_func_mode_req = "";
    if (vehicle_body_->leader_vehicle_mode_req() == 0) {
      ipts_func_mode_req = "0-NULL";
    } else if (vehicle_body_->leader_vehicle_mode_req() == 1) {
      ipts_func_mode_req = "1-LANE_CRUISE";
    } else if (vehicle_body_->leader_vehicle_mode_req() == 2) {
      ipts_func_mode_req = "2-TRAJECTORY_FOLLOW";
    }
    chassis_ss << "IptsFuncModeReq: " << ipts_func_mode_req << "\n";
  }
  
  chassis_ss << "\n";
  // show platoon info
  if (psm_state_) {
    std::string psm_state;
    if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::OFF) {
      psm_state = "OFF";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::REJECT) {
      psm_state = "REJECT";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::READY) {
      psm_state = "READY";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_INVITATION) {
      psm_state = "LEADER_JOIN_INVITATION";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMMAND) {
      psm_state = "LEADER_JOIN_COMMAND";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMPLETE) {
      psm_state = "LEADER_JOIN_COMPLETE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_PLATOONING) {
      psm_state = "LEADER_PLATOONING";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_FAILURE) {
      psm_state = "LEADER_JOIN_FAILURE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_MANOEUVRE) {
      psm_state = "LEADER_LEAVE_MANOEUVRE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_OPERATION) {
      psm_state = "LEADER_LEAVE_OPERATION";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_FAILURE) {
      psm_state = "LEADER_LEAVE_FAILURE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_OPERATION) {
      psm_state = "FOLLOW_JOIN_OPERATION";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_MANOEUVRE) {
      psm_state = "FOLLOW_JOIN_MANOEUVRE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_PLATOONING) {
      psm_state = "FOLLOW_PLATOONING";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_FAILURE) {
      psm_state = "FOLLOW_JOIN_FAILURE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_MANOEUVRE) {
      psm_state = "FOLLOW_LEAVE_MANOEUVRE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_OPERATION) {
      psm_state = "FOLLOW_LEAVE_OPERATION";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_FAILURE) {
      psm_state = "FOLLOW_LEAVE_FAILURE";
    } else if (psm_state_->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FAILURE) {
      psm_state = "FAILURE";
    } 
    chassis_ss << "PSM State: " << psm_state << "\n";
    chassis_ss << "Vehicle ID: " << psm_state_->self_state().vehicle_id() << "\n";
    chassis_ss << "Target speed: " << std::fixed << std::setprecision(0)
               << psm_state_->target_speed() << "km/h, THW: " << std::fixed
               << std::setprecision(1) << psm_state_->target_time_headway()
               << "s\n";

    chassis_ss << "PSM timestamp: " << pnc::Time::NowInDateWithSec(psm_state_->common_header().timestamp_sec()) << "\n";
  }

  chassis_ss << "\n";
  if (lead_vehicle_) {
    double speed = std::hypot(lead_vehicle_->prediction_obstacle().perception_obstacle().velocity().x(), 
                              lead_vehicle_->prediction_obstacle().perception_obstacle().velocity().y());
    double acceleration = lead_vehicle_->prediction_obstacle().perception_obstacle().acceleration().x();
    // if (v2v_lead_veh_loc_) {
    //   acceleration = v2v_lead_veh_loc_->local_localize_result.linear_acceleration_in_vehicle.x;
    // }
    std::string maneuver;
    double x, y, theta;
    int i = 0;
    for (const auto& traj : lead_vehicle_->prediction_obstacle().prediction_trajectory()) {
      if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::UNKNOWN) {
        maneuver = "UNKNOWN";
      } else if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::STATIONARY) {
        maneuver = "STATIONARY";
      } else if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::MOVING) {
        maneuver = "MOVING";
      } else if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::LEFT_CHANGE) {
        maneuver = "LEFT_CHANGE";
      } else if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::STRAIGHT) {
        maneuver = "STRAIGHT";
      } else if (traj.maneuver_type() == perception_em_msgs::msg::PredictionTrajectory::RIGHT_CHANGE) {
        maneuver = "RIGHT_CHANGE";
      } 

      for (const auto& pt : traj.trajectory()) {
        if (i == 0) {
          x = pt.path_point().x();
          y = pt.path_point().y();
          theta = pt.path_point().theta();
        }
        i++;
      }
    }

    std::string trun_signal = "None";
    if (lead_vehicle_->veh_body_info().light_info().left_turnlight_status() &&
        lead_vehicle_->veh_body_info().light_info().right_turnlight_status()) {
      trun_signal = "Both";
    } else if (lead_vehicle_->veh_body_info().light_info().left_turnlight_status()) {
      trun_signal = "Left";
    } else if (lead_vehicle_->veh_body_info().light_info().right_turnlight_status()) {
      trun_signal = "Right";
    }

    std::string leader_trailer_status = "";
    if (lead_vehicle_->pred_v2v_hmi_veh_conf().towing() == 0) {
      leader_trailer_status = "invalid";
    } else if (lead_vehicle_->pred_v2v_hmi_veh_conf().towing() == 1) {
      leader_trailer_status = "joined";
    } else if (lead_vehicle_->pred_v2v_hmi_veh_conf().towing() == 2) {
      leader_trailer_status = "not joined";
    }

    chassis_ss 
      << "Lead Vehicle Info (Predicition)" 
      << "\n"
      << "timestamp: " << pnc::Time::NowInDateWithSec(pre_lead_vehicle_->common_header().timestamp_sec()) 
      << "\n"
      << std::fixed << std::setprecision(2)
      << "local ( "
      << lead_vehicle_->local_localize_state().x()  << ", "
      << lead_vehicle_->local_localize_state().y() << ", "
      << lead_vehicle_->local_localize_state().theta()<< " )" << "\n"
      << "UTM ( " 
      << x << ", "
      << y << ", "
      << theta << " )"  
      << "\n"
      << "v: " << speed << " m/s ("
      << std::fixed << std::setprecision(0)
      << speed * 3.6
      << " km/h), a: " 
      << std::fixed << std::setprecision(2)
      << acceleration << " m/s2"
      << "\n"
      << "motor_torque_actual: " 
      << lead_vehicle_->chassis_info().motor_torque_actual() << " Nm" << "\n"
      << "message source: " << int(lead_vehicle_->prediction_obstacle().perception_obstacle().message_source())
      << "\n"
      << "TurnSignal: " << trun_signal << ", Trailer: " << leader_trailer_status
      << "\n"
      << "Maneuver: " << maneuver
      << "\n";
    if (v2v_lead_veh_loc_) {
      chassis_ss << "global state: " + std::to_string(int(v2v_lead_veh_loc_->global_localize_state())) + "\n";
    }
  } else if (v2v_lead_veh_loc_) {
    double speed = v2v_lead_veh_loc_->local_localize_result().velocity_in_vehicle().x();
    double acceleration = v2v_lead_veh_loc_->local_localize_result().linear_acceleration_in_vehicle().x();

    chassis_ss 
      << "Lead Vehicle Info (V2V-Localize)" 
      << "\n"
      << "timestamp: " << pnc::Time::NowInDateWithSec(v2v_lead_veh_loc_->common_header().timestamp_sec()) 
      << "\n"
      << std::fixed << std::setprecision(2)
      << "UTM ( " 
      << v2v_lead_veh_loc_->global_localize_result().global_level().mercator_x() << ", "
      << v2v_lead_veh_loc_->global_localize_result().global_level().mercator_y() << ", "
      << (v2v_lead_veh_loc_->global_localize_result().global_level().yaw() + M_PI_2) << " )"  << "\n" 
      << "\n"
      << "v: " << speed << " m/s ("
      << std::fixed << std::setprecision(0)
      << speed * 3.6
      << " km/h), a: " 
      << std::fixed << std::setprecision(2)
      << acceleration << " m/s2"
      << "\n";
  }
  {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      chassis_ss
        << "\n"
        << "Deviation Statistics:" << "\n"
        << "All Time:" << "\n"
        << "....Max Pose: "
        << std::fixed << std::setprecision(2)
        << all_statistics_.position_error
        << "m, (Left: "
        << all_statistics_.left_position_error
        << ", Right: " 
        << all_statistics_.right_position_error
        << "), Mean Pose: "
        << all_statistics_.mean_position_error
        << "m" 
        << "\n"
        << "....Max Speed: "
        << all_statistics_.speed_error
        << "m/s, Mean Speed: "
        << all_statistics_.mean_speed_error
        << "m/s"
        << "\n"

        << "Current Time:" << "\n"
        << "....Pose: "
        << std::fixed << std::setprecision(2)
        << current_statistics_.position_error
        << "m," 
        << " Speed: "
        << current_statistics_.speed_error
        << "m/s";
  }

  chassis_ss 
    << "\n"
    << "\n"
    << "Sensorparam: "
    << HandleSensorParamsTopic();

  chassis_ss << "\n" << "\n" << "Emlane source: " << em_lane_source_ << ", quality: " << em_lane_quality_;

  chassis_ss << "\n" << "\n" << "Traffic_light: ";
  if (!use_rviz_sh_ && pnc::Time::NowInSeconds() - last_traffic_lights_timestamp_ < 0.5) {
    for (auto& light : traffic_lights_map_) {
      std::string color = "UNKNOWN";
      if (light.second == Color::RED) {
        color = "RED";
      } else if (light.second == Color::GREEN) {
        color = "GREEN";
      } else if (light.second == Color::YELLOW) {
        color = "YELLOW";
      }
      chassis_ss << "\n" << "Color: " << color << ", lane_ids: " << light.first;
    }
  } else {
    chassis_ss << "\n" << "Color: " << "Loss";
  }
  chassis_ov_msg->set_text(chassis_ss.str());
  chassis_ov_msg->mutable_fg_color()->set_a(1.0);
  chassis_ov_msg->mutable_fg_color()->set_r(0.96f);
  chassis_ov_msg->mutable_fg_color()->set_g(0.22f);
  chassis_ov_msg->mutable_fg_color()->set_b(0.06f);
  chassis_ov_msg->set_width(200);
  chassis_ov_msg->set_height(40);
  chassis_ov_msg->set_text_size(13);
  chassis_overlay_pub_->Publish(chassis_ov_msg);
}

void DebugTool::RoutingCallback(const std::shared_ptr<routing_msgs::msg::RoutingInfo>& msg) {
  std::get<0>(routing_info_) = msg->mercator_x();
  std::get<1>(routing_info_) = msg->mercator_y();
  std::get<2>(routing_info_) = msg->direction();
}

void DebugTool::PublishRouting() {
  if (!localization_) return;
  auto text_marker = std::make_shared<visualization_msgs::msg::Marker>();
  text_marker->mutable_header()->set_frame_id("vehicle");
  if (FLAGS_use_utm_coordinate) {
    text_marker->mutable_header()->set_frame_id("local");
  }
  text_marker->set_action(visualization_msgs::msg::Marker::ADD);
  auto x_offset = std::get<0>(routing_info_) -
                  localization_->global_localize_result().global_level().mercator_x();
  auto y_offset = std::get<1>(routing_info_) -
                  localization_->global_localize_result().global_level().mercator_y();
  auto cos =
      std::cos(localization_->global_localize_result().global_level().yaw() + M_PI_2);
  auto sin =
      std::sin(localization_->global_localize_result().global_level().yaw() + M_PI_2);
  text_marker->mutable_pose()->mutable_position()->set_x(x_offset * cos + y_offset * sin - x_1_);
  text_marker->mutable_pose()->mutable_position()->set_y(y_offset * cos - x_offset * sin - y_1_);
  text_marker->mutable_pose()->mutable_orientation()->set_w(1.0);
  text_marker->set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
  text_marker->mutable_scale()->set_z(3.0);
  text_marker->mutable_color()->set_b(0.0);
  text_marker->mutable_color()->set_g(140.0 / 255.0);
  text_marker->mutable_color()->set_r(1.0);
  text_marker->mutable_color()->set_a(1.0);

  std::ostringstream str;
  switch (std::get<2>(routing_info_)) {
    case 1:
      str << "L";
      break;
    case 2:
      str << "R";
      break;
    default:
      str << "S";
      break;
  }
  text_marker->set_text(str.str());

  routing_marker_pub_->Publish(text_marker);
}

void DebugTool::HandlePoseHistory() {
  is_lead_vailed_ = true;
  is_ego_vailed_ = true;
  if (lead_vehicle_ == nullptr || !find_lead_vehicle_) {
    is_lead_vailed_ = false;
    lv_pose_his_.clear();
    return;
  }

  if (localization_ == nullptr) {
    is_ego_vailed_ = false;
    return;
  }
  
  if (lead_vehicle_->prediction_obstacle().prediction_trajectory_size() == 0 ||
      lead_vehicle_->prediction_obstacle().prediction_trajectory(0).trajectory_size() == 0) {
    return;
  }

  PoseInfo lv_pose(lead_vehicle_->prediction_obstacle().prediction_trajectory(0).trajectory(0).path_point().x(), 
                   lead_vehicle_->prediction_obstacle().prediction_trajectory(0).trajectory(0).path_point().y(), 
                   lead_vehicle_->prediction_obstacle().prediction_trajectory(0).trajectory(0).path_point().theta(), 0.0);
  PoseInfo ego_pose(x_1_, y_1_, theta_1_, 0.0);

  ego_local_loc_x_ = localization_->local_localize_result().position().x();
  ego_local_loc_y_ = localization_->local_localize_result().position().y();
  ego_local_loc_theta_ = localization_->local_localize_result().euler_ypr().x();

  pnc::LocalizationPose prediciton_localize;
  prediciton_localize.set_x(pre_lead_vehicle_->local_localize_state().x());
  prediciton_localize.set_y(pre_lead_vehicle_->local_localize_state().y());
  prediciton_localize.set_theta(pre_lead_vehicle_->local_localize_state().theta());

  if (!FLAGS_use_utm_coordinate) {
    ego_pose.x = ego_local_loc_x_;
    ego_pose.y = ego_local_loc_y_;
    ego_pose.theta = ego_local_loc_theta_;

    pnc::TransformVehicleToLocalCoord(
        prediciton_localize.x(), prediciton_localize.y(),
        prediciton_localize.theta(), &lv_pose.x, &lv_pose.y, &lv_pose.theta);

    constexpr double shift_dis = 2.535;
    if ((lead_vehicle_->prediction_obstacle().perception_obstacle()
                 .message_source() == 2 ||
         (lead_vehicle_->prediction_obstacle().perception_obstacle()
                  .message_source() == 1 &&
          lead_vehicle_->prediction_obstacle().perception_obstacle().id() == 0)) &&
        lead_vehicle_->pred_v2v_hmi_veh_conf().towing() != 2) {
      lv_pose.x = lv_pose.x + shift_dis * cos(lv_pose.theta);
      lv_pose.y = lv_pose.y + shift_dis * sin(lv_pose.theta);
    }
  }

  is_lead_vailed_ = is_lead_vailed_ && (std::fabs(lv_pose.x) > 1e-10 ||
                                        std::fabs(lv_pose.y) > 1e-10);
  is_ego_vailed_ = is_ego_vailed_ && (std::fabs(ego_pose.x) > 1e-10 ||
                                      std::fabs(ego_pose.y) > 1e-10);
  
  if (is_ego_vailed_) {
    if (ego_pose_his_.empty()) {
      ego_pose.s = 0.0;
    } else {
      ego_pose.s = ego_pose_his_.back().s + std::hypot(ego_pose.x - ego_pose_his_.back().x,
                                                       ego_pose.y - ego_pose_his_.back().y);
    }

    if (ego_pose_his_.empty() || ego_pose.s - ego_pose_his_.back().s > 0.5 - 1e-10) {
      ego_pose_his_.push_back(ego_pose);
    }

    if (!ego_pose_his_.empty() && ego_pose_his_.back().s > 50.0 + 1e-10) {
      double delete_s = ego_pose_his_.back().s - 50.0;
      auto iter = ego_pose_his_.begin();
      while (iter != ego_pose_his_.end() && 
             iter->s < delete_s - 1e-10) {
        ++iter;
      }
      ego_pose_his_.erase(ego_pose_his_.begin(), iter);

      if (!ego_pose_his_.empty()) {
        double start_s = ego_pose_his_.front().s;
        for (auto& pt : ego_pose_his_) {
          pt.s -= start_s;
        }
      }
    }
  }
  {
    std::lock_guard<std::mutex> lk(lv_pose_his_mut_);
    if (is_lead_vailed_) {
      if (lv_pose_his_.empty()) {
        lv_pose.s = 0.0;
      } else {
        lv_pose.s = lv_pose_his_.back().s + 
                        std::hypot(lv_pose.x - lv_pose_his_.back().x,
                                  lv_pose.y - lv_pose_his_.back().y);
      }
      if (lv_pose_his_.empty() ||
          lv_pose.s - lv_pose_his_.back().s > 0.5 - 1e-10) {
        lv_pose_his_.push_back(lv_pose);
      }
    }

    if (lv_pose_his_.empty() || !is_ego_vailed_) {
      return;
    }

    int nearest_index = 0;
    double nearest_dis = std::numeric_limits<double>::max();
    int num = static_cast<int>(lv_pose_his_.size());
    for (int i = 0; i < num; ++i) {
      double dis = std::hypot(lv_pose_his_[i].x - ego_pose.x,
                              lv_pose_his_[i].y - ego_pose.y);
      if (dis < nearest_dis) {
        nearest_dis = dis;
        nearest_index = i;
      }
    }

    if (lv_pose_his_[nearest_index].s > 50.0 + 1e-10) {
      double delete_s = lv_pose_his_[nearest_index].s - 50.0;
      auto iter = lv_pose_his_.begin();
      while (iter != lv_pose_his_.end() && 
            iter->s < delete_s - 1e-10) {
        ++iter;
      }
      lv_pose_his_.erase(lv_pose_his_.begin(), iter);
      if (!lv_pose_his_.empty()) {
        double start_s = lv_pose_his_.front().s;
        for (auto& pt : lv_pose_his_) {
          pt.s -= start_s;
        }
      }
    }
  }
}

void DebugTool::HandleSpeedHistory() {
  double time_now = apollo::os::computing::time::Now();
  if (lead_vehicle_) {
    SpeedInfo lv_speed(pre_lead_vehicle_->common_header().timestamp_sec(), 
                       lead_vehicle_->prediction_obstacle().perception_obstacle().velocity().x(),
                       lead_vehicle_->prediction_obstacle().perception_obstacle().acceleration().x());
    lv_speed_his_.push_back(lv_speed);
  }

  if (localization_) {
    SpeedInfo ego_speed(time_now, v_1_, a_1_);
    ego_speed_his_.push_back(ego_speed);
  }
  
  if (!lv_speed_his_.empty()) {
    auto iter = lv_speed_his_.begin();
    while (iter != lv_speed_his_.end() && 
           (iter->timestamp - time_now < -8.0)) {
      ++iter;
    }
    lv_speed_his_.erase(lv_speed_his_.begin(), iter);
  }

  if (!ego_speed_his_.empty()) {
    auto iter = ego_speed_his_.begin();
    while (iter != ego_speed_his_.end() && 
           (iter->timestamp - time_now < -8.0)) {
      ++iter;
    }
    ego_speed_his_.erase(ego_speed_his_.begin(), iter);
  }
  
}

void DebugTool::DataStatistics() {
  if (lead_vehicle_ == nullptr || localization_ == nullptr) {
    return;
  }
  {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    // speed error
    current_statistics_.speed_error = v_1_
      - lead_vehicle_->prediction_obstacle().perception_obstacle().velocity().x();
    all_statistics_.speed_error = 
        std::fabs(all_statistics_.speed_error) > std::fabs(current_statistics_.speed_error) 
            ? all_statistics_.speed_error : current_statistics_.speed_error;
    all_statistics_.mean_speed_error = 
        (all_statistics_.mean_speed_error * static_cast<double>(speed_sequence_num_) + 
            std::fabs(current_statistics_.speed_error))
                / static_cast<double>(++speed_sequence_num_);
  }
 double position_error = 0;
  // position error
  {
    std::lock_guard<std::mutex> lk(lv_pose_his_mut_);
    if (!is_ego_vailed_ || lv_pose_his_.empty()) {
      return;
    }

    double ego_x = x_1_;
    double ego_y = y_1_;
    if (!FLAGS_use_utm_coordinate) {
      ego_x = ego_local_loc_x_;
      ego_y = ego_local_loc_y_;
    }

    PoseInfo match_pt = FindMatchPoint();
    double dx = ego_x - match_pt.x;
    double dy = ego_y - match_pt.y;
    position_error = std::hypot(dx, dy);
    double s = match_pt.s + position_error * std::cos(theta_1_ - match_pt.theta);
    double cross = dy * std::cos(match_pt.theta) - dx * std::sin(match_pt.theta);
    position_error = (cross > 0.0 ? 1.0 : -1.0) * position_error;

    if (s < lv_pose_his_.front().s - 0.5 ||
        s > lv_pose_his_.back().s + 0.5) {
      return;
    }
  }
  {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    if (position_error > 0.0) {
      current_statistics_.left_position_error = position_error;
      current_statistics_.right_position_error = 0.0;
      all_statistics_.left_position_error = 
          std::fabs(all_statistics_.left_position_error) > std::fabs(position_error)
              ? all_statistics_.left_position_error : position_error;
    } else {
      current_statistics_.left_position_error = 0.0;
      current_statistics_.right_position_error = position_error;
      all_statistics_.right_position_error = 
          std::fabs(all_statistics_.right_position_error) > std::fabs(position_error)
              ? all_statistics_.right_position_error : position_error;
    }
    current_statistics_.position_error = position_error;
    all_statistics_.position_error = 
        std::fabs(all_statistics_.position_error) > std::fabs(position_error)
            ? all_statistics_.position_error : position_error;
    all_statistics_.mean_position_error = 
        (all_statistics_.mean_position_error * static_cast<double>(position_sequence_num_) + 
            std::fabs(position_error))
                / static_cast<double>(++position_sequence_num_);
  }
}

DebugTool::PoseInfo DebugTool::FindMatchPoint() {
  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = lv_pose_his_.size();
  double ego_x = x_1_;
  double ego_y = y_1_;
  if (!FLAGS_use_utm_coordinate) {
    ego_x = ego_local_loc_x_;
    ego_y = ego_local_loc_y_;
  }
  for (std::size_t i = 0; i < num; ++i) {
    double dis = std::hypot(lv_pose_his_[i].x - ego_x,
                            lv_pose_his_[i].y - ego_y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return lv_pose_his_[index_start];
  }

  double v0x = ego_x- lv_pose_his_[index_start].x;
  double v0y = ego_y - lv_pose_his_[index_start].y;

  double v1x = lv_pose_his_[index_end].x - lv_pose_his_[index_start].x;
  double v1y = lv_pose_his_[index_end].y - lv_pose_his_[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (lv_pose_his_[index_end].s - lv_pose_his_[index_start].s);

  PoseInfo point;
  point.x = (1 - r) * lv_pose_his_[index_start].x + r * lv_pose_his_[index_end].x;
  point.y = (1 - r) * lv_pose_his_[index_start].y + r * lv_pose_his_[index_end].y;
  point.theta = (1 - r) * lv_pose_his_[index_start].theta + r * lv_pose_his_[index_end].theta;
  point.s = (1 - r) * lv_pose_his_[index_start].s + r * lv_pose_his_[index_end].s;
  return point;
}

void DebugTool::PublishTrackMarker() {
  HandlePoseHistory();
  HandleSpeedHistory();
  DataStatistics();

  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  {
    std::lock_guard<std::mutex> lk(lv_pose_his_mut_);
    if (!lv_pose_his_.empty()) {
      visualization_msgs::msg::Marker ref_marker;
      ref_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ref_marker.mutable_header()->set_frame_id("local");
      }
      // ref_marker.header.stamp = this->get_clock()->now();
      ref_marker.set_ns("lead_vehiche_path");
      if (debug_marker->markers_size() == 0) {
        ref_marker.set_id(0);
      } else {
        ref_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
      }
      ref_marker.set_type(visualization_msgs::msg::Marker::POINTS);
      ref_marker.set_action(visualization_msgs::msg::Marker::ADD);
      ref_marker.mutable_scale()->set_x(0.3);
      ref_marker.mutable_scale()->set_y(0.3);
      ref_marker.mutable_scale()->set_z(0.1);
      ref_marker.mutable_color()->set_r(1.0);
      ref_marker.mutable_color()->set_g(0.0);
      ref_marker.mutable_color()->set_b(0.0);
      ref_marker.mutable_color()->set_a(1.0f);

      if (FLAGS_use_utm_coordinate) {
        for (int i = 0; i < lv_pose_his_.size(); i++) {
          geometry_msgs::msg::Point* point = ref_marker.add_points();
          point->set_x(lv_pose_his_[i].x- x_1_);
          point->set_y(lv_pose_his_[i].y - y_1_);
          //ref_marker.points.emplace_back(std::move(point));
        }
      } else {
      for (int i = 0; i < lv_pose_his_.size(); i++) {
        geometry_msgs::msg::Point* point = ref_marker.add_points();
        double x = lv_pose_his_[i].x;
        double y = lv_pose_his_[i].y;
        pnc::TransformLocalToVehicleCoord(
              ego_local_loc_x_, ego_local_loc_y_, ego_local_loc_theta_,
              &x, &y);
        point->set_x(x);
        point->set_y(y);
        //ref_marker.points.emplace_back(std::move(point));
        }
      }
      debug_marker->add_markers()->CopyFrom(ref_marker);
    }
  }

  if (!ego_pose_his_.empty()) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.mutable_header()->set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ref_marker.mutable_header()->set_frame_id("local");
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.set_ns("ego_vehiche_path");
    if (debug_marker->markers_size() == 0) {
      ref_marker.set_id(0);
    } else {
      ref_marker.set_id(debug_marker->markers(debug_marker->markers_size() - 1).id() + 1);
    }
    ref_marker.set_type(visualization_msgs::msg::Marker::POINTS);
    ref_marker.set_action(visualization_msgs::msg::Marker::ADD);
    ref_marker.mutable_scale()->set_x(0.3);
    ref_marker.mutable_scale()->set_y(0.3);
    ref_marker.mutable_scale()->set_z(0.1);
    ref_marker.mutable_color()->set_r(1.0);
    ref_marker.mutable_color()->set_g(1.0);
    ref_marker.mutable_color()->set_b(1.0);
    
    if (FLAGS_use_utm_coordinate) {
      for (int i = 0; i < ego_pose_his_.size(); i++) {
        geometry_msgs::msg::Point* point = ref_marker.add_points();
        point->set_x(ego_pose_his_[i].x- x_1_);
        point->set_y(ego_pose_his_[i].y - y_1_);
        //ref_marker.points.emplace_back(std::move(point));
      }
    } else {
      for (int i = 0; i < ego_pose_his_.size(); i++) {
        geometry_msgs::msg::Point* point = ref_marker.add_points();
        double x = ego_pose_his_[i].x;
        double y = ego_pose_his_[i].y;
        pnc::TransformLocalToVehicleCoord(
              ego_local_loc_x_, ego_local_loc_y_, ego_local_loc_theta_,
              &x, &y);
        point->set_x(x);
        point->set_y(y);
        //ref_marker.points.emplace_back(std::move(point));
      }
    }
    debug_marker->add_markers()->CopyFrom(ref_marker);
  }

  pub_track_marker_->Publish(debug_marker);
}

void DebugTool::ControlInfoCallback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  if (!control_command_) {
    control_command_ = std::make_unique<control_msgs::msg::Control>(*msg);
  } else {
    *control_command_ = *msg;
  }
  last_control_timestamp_.store(msg->common_header().timestamp_sec(), std::memory_order_relaxed);
  PublishControlOverlayText();
}

void DebugTool::PublishControlOverlayText() {
  auto control_overlay_msg = std::make_shared<rviz_overlay_msgs::msg::OverlayText>();
  std::stringstream control_ss;
  control_ss << std::fixed;
  if (control_command_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };
    control_ss << "control timestamp: " << pnc::Time::NowInDateWithSec(last_control_timestamp_.load(std::memory_order_relaxed)) 
               << " (pub delay: " 
               << std::fixed << std::setprecision(0)
               << ((pnc::Time::NowInSeconds() - last_control_timestamp_.load(std::memory_order_relaxed)) * 1000) 
               << "ms)"
               << "\n";
    control_ss << "wheel_torque: " << roundAndFormat(control_command_->wheel_torque()) << " N·m \n";
    if (chassis_info_) {
      control_ss << "wheel_torque_actual: " << roundAndFormat(chassis_info_->motor_torque_actual()) << " N·m \n";
    }
    control_ss << "accelerate: " << roundAndFormat(control_command_->acceleration()) << " m/s2 \n";
    control_ss << "decelerate: " << roundAndFormat(control_command_->decelerate()) << " m/s2 \n";
    control_ss << "yawrate: " << roundAndFormat(yawrate_*57.3) << " ° \n";
    control_ss << "standstill brake: " << boolToString(control_command_->standstill_brake()) << " \n";
    control_ss << "emergency brake: " << boolToString(control_command_->emergency_brake_flag()) << " \n";
    control_ss << "steering: " << roundAndFormat(control_command_->steering()) << "\n";
    if (chassis_info_) {
      control_ss << "steering_actual: " << roundAndFormat(chassis_info_->steer_angle_actual()*57.3) << " ° \n";
    }
    control_ss << "steering offset: "
               << roundAndFormat(control_command_->debug().lateral_debug().steering_offset()) << " ° \n";
    control_ss << "estimated mass: " << roundAndFormat(control_command_->vehicle_mass()) << "\n";
    if (vehicle_body_) {
      control_ss << "estimated mass(ebs): " << roundAndFormat(vehicle_body_->vehicle_mass_kg()) << " kg \n";
    }
    control_ss << "sl lon err: "
               << roundAndFormat(control_command_->debug().mpc_sl_debug().mpc_s_error()) << " m \n";
    control_ss << "lateral err: "
               << roundAndFormat(control_command_->debug().mpc_sl_debug().mpc_l_error()) << " m \n";
    control_ss << "speed err: "
               << roundAndFormat(control_command_->debug().mpc_sl_debug().speed_error()) << " m/s \n";
    control_ss << "heading err: "
               << roundAndFormat(control_command_->debug().mpc_sl_debug().heading_error()*57.3) << " ° \n";
    control_ss
        << "matched kappa: "
        << roundAndFormat(control_command_->debug().mpc_sl_debug().matched_point().path_point().kappa())
        << "\n";
    control_ss << "matched acc: "
               << roundAndFormat(control_command_->debug().mpc_sl_debug().matched_point().a()) << " m/s2 \n";
     control_ss << "solver status: " << std::fixed << std::setprecision(0)
        << control_command_->debug().mpc_sl_debug().solve_status()
                << "\n";
    control_ss << "sequence number: "
               << control_command_->common_header().sequence_num() << "\n";
    // control_ss << "record_time: "
    //            << control_command_->debug.relative_record_time << "\n";

    control_ss << "Version: " << control_command_->common_header().version()
               << "\n";
  }
  control_overlay_msg->set_text(control_ss.str());
  control_overlay_msg->mutable_fg_color()->set_a(1.0);
  control_overlay_msg->mutable_fg_color()->set_r(0.96f);
  control_overlay_msg->mutable_fg_color()->set_g(0.22f);
  control_overlay_msg->mutable_fg_color()->set_b(0.06f);
  control_overlay_msg->set_width(200);
  control_overlay_msg->set_height(20);
  control_overlay_msg->set_text_size(12);
  control_overlay_pub_->Publish(control_overlay_msg);
}

void DebugTool::ControlDebugInfoCallback(
    const std::shared_ptr<control_msgs::msg::ControlDebug>& msg) {
  trajectory_time_used_by_control_ = msg->common_header().timestamp_sec();
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  if (localization_) {
    if (std::fabs(msg->position_match_point().x()) > 1e-6 && 
        std::fabs(msg->position_match_point().y()) > 1e-6) {
      visualization_msgs::msg::Marker matched_point_marker;
      matched_point_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        matched_point_marker.mutable_header()->set_frame_id("local");
      }
      matched_point_marker.set_ns("matched_position_point_marker");
      matched_point_marker.set_type(visualization_msgs::msg::Marker::POINTS);
      matched_point_marker.set_action(visualization_msgs::msg::Marker::ADD);
      if (debug_marker->markers_size() == 0) {
        matched_point_marker.set_id(0);
      } else {
        matched_point_marker.set_id(debug_marker->markers_size());
      }

      matched_point_marker.mutable_scale()->set_x(0.2);
      matched_point_marker.mutable_scale()->set_y(0.2);
      matched_point_marker.mutable_scale()->set_z(0.2);

      matched_point_marker.mutable_color()->set_r(0.0f);
      matched_point_marker.mutable_color()->set_g(1.0f);
      matched_point_marker.mutable_color()->set_b(0.0f);
      matched_point_marker.mutable_color()->set_a(1.0);

      geometry_msgs::msg::Point* matched_position_point = matched_point_marker.add_points();
      matched_position_point->set_x(msg->position_match_point().x() - x_1_);
      matched_position_point->set_y(msg->position_match_point().y() - y_1_);

      //matched_point_marker.points.push_back(matched_position_point);
      debug_marker->add_markers()->CopyFrom(matched_point_marker);
    }

    if (std::fabs(msg->time_match_point().x()) > 1e-6 && 
        std::fabs(msg->time_match_point().y()) > 1e-6) {
      visualization_msgs::msg::Marker matched_marker;

      matched_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        matched_marker.mutable_header()->set_frame_id("local");
      }
      matched_marker.set_ns("matched_point_marker");
      matched_marker.set_type(visualization_msgs::msg::Marker::POINTS);
      matched_marker.set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        matched_marker.set_id(0);
      } else {
        matched_marker.set_id(debug_marker->markers_size());
      }

      matched_marker.mutable_scale()->set_x(0.2);
      matched_marker.mutable_scale()->set_y(0.2);
      matched_marker.mutable_scale()->set_z(0.2);

      matched_marker.mutable_color()->set_r(0.0f);
      matched_marker.mutable_color()->set_g(1.0f);
      matched_marker.mutable_color()->set_b(1.0f);
      matched_marker.mutable_color()->set_a(1.0);

      geometry_msgs::msg::Point* matched_point = matched_marker.add_points();
      matched_point->set_x(msg->position_match_point().x() - x_1_);
      matched_point->set_y(msg->position_match_point().y() - y_1_);

      //matched_marker.points.push_back(matched_point);
      debug_marker->add_markers()->CopyFrom(matched_marker);
    }

    if (!msg->planning_trajectory_size() == 0) {
      visualization_msgs::msg::Marker planning_marker;
      planning_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        planning_marker.mutable_header()->set_frame_id("local");
      }
      planning_marker.set_ns("planning_trajectory");
      planning_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      planning_marker.set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        planning_marker.set_id(0);
      } else {
        planning_marker.set_id(debug_marker->markers_size());
      }

      planning_marker.mutable_scale()->set_x(0.1);
      planning_marker.mutable_scale()->set_y(0.1);
      planning_marker.mutable_scale()->set_z(0.1);

      planning_marker.mutable_color()->set_r(0.0f);
      planning_marker.mutable_color()->set_g(1.0f);
      planning_marker.mutable_color()->set_b(0.0f);
      planning_marker.mutable_color()->set_a(1.0);

      for (const auto& point : msg->planning_trajectory()) {
        geometry_msgs::msg::Point* pt = planning_marker.add_points();
        pt->set_x(point.x() - x_1_);
        pt->set_y(point.y() - y_1_);
        //planning_marker.points.push_back(std::move(pt));
      }
      debug_marker->add_markers()->CopyFrom(planning_marker);
    }

    if (!msg->resample_trajectory_size() == 0) {
      visualization_msgs::msg::Marker resample_marker;
      resample_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        resample_marker.mutable_header()->set_frame_id("local");
      }
      resample_marker.set_ns("resample_trajectory");
      resample_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      resample_marker.set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        resample_marker.set_id(0);
      } else {
        resample_marker.set_id(debug_marker->markers_size());
      }

      resample_marker.mutable_scale()->set_x(0.1);
      resample_marker.mutable_scale()->set_y(0.1);
      resample_marker.mutable_scale()->set_z(0.1);

      resample_marker.mutable_color()->set_r(1.0f);
      resample_marker.mutable_color()->set_g(0.0f);
      resample_marker.mutable_color()->set_b(0.0f);
      resample_marker.mutable_color()->set_a(1.0);

      resample_marker.mutable_pose()->mutable_orientation()->set_x(0.0);
      resample_marker.mutable_pose()->mutable_orientation()->set_y(0.0);
      resample_marker.mutable_pose()->mutable_orientation()->set_z(0.0);
      resample_marker.mutable_pose()->mutable_orientation()->set_w(1.0);

      for (const auto& point : msg->resample_trajectory()) {
        geometry_msgs::msg::Point* pt = resample_marker.add_points();
        pt->set_x(point.x() - x_1_);
        pt->set_y(point.y() - y_1_);
        //resample_marker.points.push_back(std::move(pt));
      }
      debug_marker->add_markers()->CopyFrom(resample_marker);
    }

    if (!msg->predicted_trajectory_size() == 0) {
      visualization_msgs::msg::Marker predicted_marker;
      predicted_marker.mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        predicted_marker.mutable_header()->set_frame_id("local");
      }
      predicted_marker.set_ns("predicted_trajectory");
      predicted_marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      predicted_marker.set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        predicted_marker.set_id(0);
      } else {
        predicted_marker.set_id(debug_marker->markers_size());
      }

      predicted_marker.mutable_scale()->set_x(0.1);
      predicted_marker.mutable_scale()->set_y(0.1);
      predicted_marker.mutable_scale()->set_z(0.1);

      predicted_marker.mutable_color()->set_r(0.0f);
      predicted_marker.mutable_color()->set_g(0.0f);
      predicted_marker.mutable_color()->set_b(1.0f);
      predicted_marker.mutable_color()->set_a(1.0);

      predicted_marker.mutable_pose()->mutable_orientation()->set_x(0.0);
      predicted_marker.mutable_pose()->mutable_orientation()->set_y(0.0);
      predicted_marker.mutable_pose()->mutable_orientation()->set_z(0.0);
      predicted_marker.mutable_pose()->mutable_orientation()->set_w(1.0);

      for (const auto& point : msg->predicted_trajectory()) {
        geometry_msgs::msg::Point* pt = predicted_marker.add_points();
        pt->set_x(point.x() - x_1_);
        pt->set_y(point.y() - y_1_);
        //predicted_marker.points.push_back(std::move(pt));
      }
      debug_marker->add_markers()->CopyFrom(predicted_marker);
    }
  }
  control_debug_marker_pub_->Publish(debug_marker);
}


void DebugTool::SafetyControlInfoCallback(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg)
{
  if (!safety_command_) {
    safety_command_ = std::make_unique<safety_msgs::msg::SafetyOutput>(*msg);
  } else {
    *safety_command_ = *msg;
  }
 
  MLOG(DEBUG_TOOL, INFO) << "SafetyControlInfoCallback. ";
  PublishSafetyControlOverlayText();
  PublishSafetyFusion0BoxMarker();
}

void DebugTool::SafetyMonitorInfoCallback(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg)
{
  if (!safety_monitor_) {
    safety_monitor_ = std::make_unique<safety_msgs::msg::SafetyOutput>(*msg);
  } else {
    *safety_monitor_ = *msg;
  }

  MLOG(DEBUG_TOOL, INFO) << "SafetyMonitorInfoCallback. ";
  PublishSafetyMonitorOverlayText();

}

void DebugTool::PublishSafetyControlOverlayText() {
  auto safety_overlay_msg = std::make_shared<rviz_overlay_msgs::msg::OverlayText>();
  std::stringstream safety_ss;
  safety_ss << std::fixed;
  if (safety_command_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };

    safety_ss << "risk_type: " << roundAndFormat(safety_command_->risk_type()) << " \n";
    safety_ss << "risk_level: " << roundAndFormat(safety_command_->risk_level()) << " \n";
    safety_ss << "emergency_brake_required: " << roundAndFormat(safety_command_->emergency_brake_required()) << " \n";
    safety_ss << "decelerate: " << roundAndFormat(safety_command_->decelerate()) << " m/s2 \n";
    safety_ss << "sequence number: "
               << safety_command_->header().seq() << "\n";
    safety_ss << "error_code: " << roundAndFormat(safety_command_->error_code()) << " \n";
    safety_ss << "obs id: " << roundAndFormat(safety_command_->reserved_5()) << " \n";
    safety_ss << "obs distance: " << roundAndFormat(safety_command_->reserved_1()) << " \n";
    safety_ss << "d_min: " << roundAndFormat(safety_command_->reserved_3()) << " \n";


    // safety_ss << "Version: " << safety_command_->common_header.version
    //            << "\n";
  }

  safety_overlay_msg->set_text(safety_ss.str());
  safety_overlay_msg->mutable_fg_color()->set_a(1.0);
  safety_overlay_msg->mutable_fg_color()->set_r(0.96f);
  safety_overlay_msg->mutable_fg_color()->set_g(0.22f);
  safety_overlay_msg->mutable_fg_color()->set_b(0.06f);
  safety_overlay_msg->set_width(200);
  safety_overlay_msg->set_height(20);
  safety_overlay_msg->set_text_size(12);

  // safety_overlay_msg.horizontal_alignment = safety_overlay_msg.RIGHT;   // 左对齐
  // safety_overlay_msg.vertical_alignment = safety_overlay_msg.TOP;       // 顶部对齐
  // safety_overlay_msg.horizontal_distance = 10;                          // 距离左边框10像素
  // safety_overlay_msg.vertical_distance = 50;                            // 距离上边框10像素


  safety_control_overlay_pub_->Publish(safety_overlay_msg);

}

void DebugTool::PublishSafetyFusion0BoxMarker() {
  auto marker_array = std::make_shared<visualization_msgs::msg::MarkerArray>();

  bool valid = false;
  double x = 0.0, y = 0.0, length = 0.0, width = 0.0, heading = 0.0;
  double reserved_6 = 0.0;
  if (safety_command_ && safety_command_->has_safety_control_debug()) {
    const auto& d = safety_command_->safety_control_debug();
    x = d.reserved_1();
    y = d.reserved_2();
    length = d.reserved_3();
    width = d.reserved_4();
    heading = d.reserved_5();
    reserved_6 = d.reserved_6();
    // reserved_6 == 5.0: AES fusion0 debug wrote this frame (not LOCP).
    const bool aes_flag = (std::fabs(reserved_6 - 5.0) < 1.0);
    const bool size_ok =
        (length > 0.5 && length < 30.0 && width > 0.3 && width < 6.0);
    const bool pose_ok =
        (x > -10.0 && x < 50.0 && y > -10.0 && y < 10.0);
    valid = size_ok && aes_flag && pose_ok;
  }

  // Same convention as PredictionObstaclesCallback object_model.
  std::string frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    frame_id = "local";
  }

  auto stamp_header = [&](visualization_msgs::msg::Marker* marker) {
    marker->mutable_header()->set_frame_id(frame_id);
    if (localization_) {
      const double ts = localization_->common_header().timestamp_sec();
      marker->mutable_header()->mutable_stamp()->set_sec(ts);
      marker->mutable_header()->mutable_stamp()->set_nanosec(
          (ts - marker->header().stamp().sec()) * 1e9);
    }
  };

  if (!valid) {
    visualization_msgs::msg::Marker* clear_marker = marker_array->add_markers();
    stamp_header(clear_marker);
    clear_marker->set_ns("aes_fusion0_box");
    clear_marker->set_id(0);
    clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
    MLOG(DEBUG_TOOL, INFO) << "Skip aes_fusion0_box: x=" << x << ", y=" << y
                           << ", length=" << length << ", width=" << width
                           << ", heading=" << heading
                           << ", reserved_6=" << reserved_6;
  } else {
    // reserved_1/2 carry fusion0.PosnX/Y (= perc_center + half_length along
    // heading when fusion0 is active). Green FUSION/HOST boxes use
    // perception_obstacle.position() as the CUBE center — undo the half-length
    // shift so the pink box overlaps the tracked front vehicle in the same lane.
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double hx = length * 0.5;
    const double center_x = x - hx * c;
    const double center_y = y - hx * s;

    const double disp_x = center_x - x_1_;
    const double disp_y = center_y - y_1_;

    constexpr double kHeight = 1.8;
    Quaternion q;
    q.setRPY(0.0, 0.0, heading);

    visualization_msgs::msg::Marker* fill = marker_array->add_markers();
    stamp_header(fill);
    fill->set_ns("aes_fusion0_box");
    fill->set_id(1);
    fill->set_type(visualization_msgs::msg::Marker::CUBE);
    fill->set_action(visualization_msgs::msg::Marker::ADD);
    fill->mutable_pose()->mutable_position()->set_x(disp_x);
    fill->mutable_pose()->mutable_position()->set_y(disp_y);
    fill->mutable_pose()->mutable_position()->set_z(kHeight * 0.5);
    fill->mutable_pose()->mutable_orientation()->set_x(q.x());
    fill->mutable_pose()->mutable_orientation()->set_y(q.y());
    fill->mutable_pose()->mutable_orientation()->set_z(q.z());
    fill->mutable_pose()->mutable_orientation()->set_w(q.w());
    fill->mutable_scale()->set_x(length);
    fill->mutable_scale()->set_y(width);
    fill->mutable_scale()->set_z(kHeight);
    fill->mutable_color()->set_r(1.0);
    fill->mutable_color()->set_g(0.08);
    fill->mutable_color()->set_b(0.58);
    fill->mutable_color()->set_a(0.45);

    visualization_msgs::msg::Marker* wire = marker_array->add_markers();
    stamp_header(wire);
    wire->set_ns("aes_fusion0_box");
    wire->set_id(2);
    wire->set_type(visualization_msgs::msg::Marker::LINE_LIST);
    wire->set_action(visualization_msgs::msg::Marker::ADD);
    wire->mutable_pose()->mutable_position()->set_x(disp_x);
    wire->mutable_pose()->mutable_position()->set_y(disp_y);
    wire->mutable_pose()->mutable_position()->set_z(0.0);
    wire->mutable_pose()->mutable_orientation()->set_x(q.x());
    wire->mutable_pose()->mutable_orientation()->set_y(q.y());
    wire->mutable_pose()->mutable_orientation()->set_z(q.z());
    wire->mutable_pose()->mutable_orientation()->set_w(q.w());
    wire->mutable_scale()->set_x(0.35);
    wire->mutable_color()->set_r(1.0);
    wire->mutable_color()->set_g(0.08);
    wire->mutable_color()->set_b(0.58);
    wire->mutable_color()->set_a(1.0);

    const double dx = length * 0.5;
    const double dy = width * 0.5;
    const double z0 = 0.0;
    const double z1 = kHeight;
    geometry_msgs::msg::Point corners[8];
    const double local_xy[4][2] = {{dx, dy}, {dx, -dy}, {-dx, -dy}, {-dx, dy}};
    for (int i = 0; i < 4; ++i) {
      corners[i].set_x(local_xy[i][0]);
      corners[i].set_y(local_xy[i][1]);
      corners[i].set_z(z0);
      corners[i + 4].set_x(local_xy[i][0]);
      corners[i + 4].set_y(local_xy[i][1]);
      corners[i + 4].set_z(z1);
    }
    const int edges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0},
                              {4, 5}, {5, 6}, {6, 7}, {7, 4},
                              {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (const auto& e : edges) {
      wire->add_points()->CopyFrom(corners[e[0]]);
      wire->add_points()->CopyFrom(corners[e[1]]);
    }

    MLOG(DEBUG_TOOL, INFO) << "Publish aes_fusion0_box: reserved_xy=(" << x
                           << ", " << y << "), center_xy=(" << center_x
                           << ", " << center_y << "), disp_xy=(" << disp_x
                           << ", " << disp_y << "), length=" << length
                           << ", width=" << width << ", heading=" << heading
                           << ", reserved_6=" << reserved_6;
  }

  if (safety_fusion0_box_marker_pub_) {
    safety_fusion0_box_marker_pub_->Publish(marker_array);
  }
}

void DebugTool::PublishSafetyMonitorOverlayText() {
  auto safety_overlay_msg = std::make_shared<rviz_overlay_msgs::msg::OverlayText>();
  std::stringstream safety_ss;
  safety_ss << std::fixed;
  if (safety_monitor_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };

    safety_ss << "risk_type: " << roundAndFormat(safety_monitor_->risk_type()) << " \n";
    safety_ss << "risk_level: " << roundAndFormat(safety_monitor_->risk_level()) << " \n";
    safety_ss << "sequence number: " << safety_monitor_->header().seq() << "\n";
    safety_ss << "error_code: " << roundAndFormat(safety_monitor_->error_code()) << " \n";

    // safety_ss << "emergency_brake_required: " << roundAndFormat(safety_monitor_->emergency_brake_required) << " \n";
    // safety_ss << "decelerate: " << roundAndFormat(safety_monitor_->decelerate) << " m/s2 \n";
    // safety_ss << "Version: " << safety_monitor_->common_header.version
    //            << "\n";
  }

  safety_overlay_msg->set_text(safety_ss.str());
  safety_overlay_msg->mutable_fg_color()->set_a(1.0);
  safety_overlay_msg->mutable_fg_color()->set_r(0.96f);
  safety_overlay_msg->mutable_fg_color()->set_g(0.22f);
  safety_overlay_msg->mutable_fg_color()->set_b(0.06f);
  safety_overlay_msg->set_width(200);
  safety_overlay_msg->set_height(20);
  safety_overlay_msg->set_text_size(12);

  // safety_overlay_msg.horizontal_alignment = safety_overlay_msg.RIGHT;
  // safety_overlay_msg.vertical_alignment = safety_overlay_msg.BOTTOM; 
  // safety_overlay_msg.horizontal_distance = 10;
  // safety_overlay_msg.vertical_distance = 50;              


  safety_monitor_overlay_pub_->Publish(safety_overlay_msg);

}

/*
void DebugTool::OccInfoCallback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  if (!occ_detection_) {
    occ_detection_ = std::make_unique<perception_em_msgs::msg::TrailerDetection>(*msg);
  } else {
    *occ_detection_ = *msg;
  }
 
  MLOG(DEBUG_TOOL, INFO) << "OccInfoCallback. ";
  PublishOccPointClouds();
}

void DebugTool::PublishOccPointClouds() {
  // auto timer = occ_detection_->header.timestamp_sec;

  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.set_action(visualization_msgs::msg::Marker::DELETEALL);
  debug_marker->add_markers()->CopyFrom(clear_marker);

  if (occ_detection_->body_pts_size()) {
    visualization_msgs::msg::Marker occ_marker;
    occ_marker.mutable_header()->set_frame_id("vehicle");
    occ_marker.set_ns("occ_points");
    occ_marker.set_type(visualization_msgs::msg::Marker::POINTS);
    occ_marker.set_action(visualization_msgs::msg::Marker::ADD);

    if (debug_marker->markers_size() == 0) {
      occ_marker.set_id(0);
    } else {
      occ_marker.set_id(debug_marker->markers_size());
    }

    occ_marker.mutable_scale()->set_x(0.2);
    occ_marker.mutable_scale()->set_y(0.2);
    occ_marker.mutable_scale()->set_z(0.1);

    occ_marker.mutable_color()->set_r(0.0f);
    occ_marker.mutable_color()->set_g(1.0f);
    occ_marker.mutable_color()->set_b(0.0f);
    occ_marker.mutable_color()->set_a(1.0);

    for (const auto& point : occ_detection_->body_pts()) {
      geometry_msgs::msg::Point* pt = occ_marker.add_points();
      pt->set_x(point.x());
      pt->set_y(point.y());
    }

    debug_marker->add_markers()->CopyFrom(occ_marker);
  }

  MLOG(DEBUG_TOOL, INFO) << "pub occ points.";
  occ_marker_pub_1_->Publish(debug_marker);
}
*/
std::string DebugTool::HandleSensorParamsTopic() {
  if (!sensorparam_) {
    return "Lost!";
  } else {
    double delay = pnc::Time::NowInSeconds() - sensorparam_->header().timestamp_sec();
    std::string res = sensorparam_->car_id() + ", DelayTime: " + std::to_string(delay) + "s.";
    return res;
  }
}

void DebugTool::OccInfoCallback(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
  if (!occ_detection_) {
    occ_detection_ = std::make_unique<perception_em_msgs::msg::OccObstacles>(*msg);
  } else {
    *occ_detection_ = *msg;
  }

  MLOG(DEBUG_TOOL, INFO) << "OccInfoCallback. ";
  PublishOccPointPolygons();
}

void DebugTool::PublishOccPointPolygons() {
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = debug_marker->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //debug_marker.markers.push_back(clear_marker);

  if (!(occ_detection_->occ_obstacles_size() == 0)) {
    for (const auto& occ_obstacle : occ_detection_->occ_obstacles()) {
      visualization_msgs::msg::Marker* occ_marker = debug_marker->add_markers();
      occ_marker->mutable_header()->set_frame_id("vehicle");
      occ_marker->set_ns("occ_polygons");
      occ_marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      occ_marker->set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 1) {
        occ_marker->set_id(0);
      } else {
        occ_marker->set_id(debug_marker->markers_size() - 1);
      }

      occ_marker->mutable_scale()->set_x(0.2);
      occ_marker->mutable_scale()->set_y(0.2);
      occ_marker->mutable_scale()->set_z(0.1);

      occ_marker->mutable_color()->set_r(0.0f);
      occ_marker->mutable_color()->set_g(1.0f);
      occ_marker->mutable_color()->set_b(0.0f);
      occ_marker->mutable_color()->set_a(1.0);

      for (const auto& point : occ_obstacle.occ_points()) {
        geometry_msgs::msg::Point* pt = occ_marker->add_points();
        pt->set_x(point.x());
        pt->set_y(point.y());
        //occ_marker.points.push_back(std::move(pt));
      }
      if (!(occ_obstacle.occ_points_size() == 0)) {
        geometry_msgs::msg::Point* pt = occ_marker->add_points();
        pt->set_x(occ_obstacle.occ_points(0).x());
        pt->set_y(occ_obstacle.occ_points(0).y());
        //occ_marker.points.push_back(std::move(pt));
      }

      //debug_marker.markers.push_back(occ_marker);
    }
  }

  if (!(occ_detection_->occ_obstacles_size() == 0)) {
    for (const auto& occ_obstalce : occ_detection_->occ_obstacles()) {
      if (occ_obstalce.occ_points_size() < 3) {
        continue;
      }

      visualization_msgs::msg::Marker* marker = debug_marker->add_markers();
      marker->mutable_header()->set_frame_id("vehicle");
      marker->set_ns("occ_info");
      marker->set_type(visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      marker->set_action(visualization_msgs::msg::Marker::ADD);
      marker->mutable_scale()->set_z(0.6);
      marker->mutable_color()->set_r(1.0);
      marker->mutable_color()->set_g(1.0);
      marker->mutable_color()->set_b(1.0);
      marker->mutable_color()->set_a(0.2);

      if (debug_marker->markers_size() == 1) {
        marker->set_id(0);
      } else {
        marker->set_id(debug_marker->markers_size() - 1);
      }
      
      double x = 0.0, y = 0.0;
      for (const auto& point : occ_obstalce.occ_points()) {
        x += point.x();
        y += point.y();
      }
      x = x / occ_obstalce.occ_points_size();
      y = y / occ_obstalce.occ_points_size();

      marker->mutable_pose()->mutable_position()->set_x(x);
      marker->mutable_pose()->mutable_position()->set_y(y);
      marker->mutable_pose()->mutable_position()->set_z(0.0);
      
      auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
      const double occ_speed =
          std::hypot(occ_obstalce.velocity().x(), occ_obstalce.velocity().y()) *
          sign(occ_obstalce.velocity().x());

      std::stringstream ss;
      ss << std::fixed;
      ss << "id:" << occ_obstalce.id() << "\n"
         << "v:" << std::fixed << std::setprecision(3) << occ_speed << "\n"
         << "\n";
      marker->set_text(ss.str());

      //debug_marker.markers.push_back(marker);
    }
  }

  MLOG(DEBUG_TOOL, INFO) << "pub occ polygons.";
  occ_marker_pub_->Publish(debug_marker);
}

}  // namespace planning
}  // namespace simulator
}  // namespace deepway

APOLLO_REGISTER_COMPONENT(deepway::simulator::planning::DebugTool)
