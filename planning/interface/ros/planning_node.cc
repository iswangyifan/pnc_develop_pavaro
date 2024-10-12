/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/ros/planning_node.h"

#include <chrono>
#include <iostream>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "common/planning_gflags/planning_gflags.h"
#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"
#include "pnc_map/data_pool.h"
#include "tf2/LinearMath/Quaternion.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"

PlanningNode::PlanningNode(const rclcpp::NodeOptions& options) : Node("planning",options) {
  DeclareParameter();
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  deepway::pnc::File::LogGflagConfig(gflag_config_file_path_);
  ResetFilePath();
  // static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr{
  //     new deepway::pnc::GlogHelper{"planning"}};
  AINFO << "planning Node Created!";

  auto GenerateCallbackGroup = [this]() {
    return this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
  };

  auto GenerateSubOpt = [=]() {
    auto sub_opt_prediction = rclcpp::SubscriptionOptions();
    sub_opt_prediction.callback_group = GenerateCallbackGroup();
    return sub_opt_prediction;
  };

  // Create Subscriptions
  // 1. Subscripte prediction
  std::string prediction_topic = "/perception/em/prediction";
  sub_prediction_ =
      this->create_subscription<perception_em_msgs::msg::PredictionObstacles>(
          prediction_topic, 10,
          std::bind(&PlanningNode::prediction_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // 2. Subscripte trailer detection
  std::string trailer_detection_topic =
      "/perception/em/inner/lidar_trailer_detection";
  sub_trailer_detection_ =
      this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
          trailer_detection_topic, 10,
          std::bind(&PlanningNode::trailer_detection_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // 3. Subscripte em lanes
  std::string emlanes_topic = "/perception/em/lanes";
  sub_emlanes_ = this->create_subscription<perception_em_msgs::msg::EmLanes>(
      emlanes_topic, 10,
      std::bind(&PlanningNode::emlanes_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  // 4. Subscripte localization
  std::string localization_topic = "/localization/output";
  sub_localization_ =
      this->create_subscription<localization_msgs::msg::LocalizeOutput>(
          localization_topic, 10,
          std::bind(&PlanningNode::localization_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // 5. Subscripte chassis
  // std::string brake_topic = "/data_interface/chassis/brake";
  // sub_brake_ = this->create_subscription<chassis_msgs::msg::BrakeInfo>(
  //     brake_topic, 10,
  //     std::bind(&PlanningNode::brake_callback, this, std::placeholders::_1),
  //     GenerateSubOpt());

  // std::string throttle_topic = "/data_interface/chassis/throttle";
  // sub_throttle_ = this->create_subscription<chassis_msgs::msg::ThrottleInfo>(
  //     throttle_topic, 10,
  //     std::bind(&PlanningNode::throttle_callback, this, std::placeholders::_1),
  //     GenerateSubOpt());

  // std::string steer_topic = "/data_interface/chassis/steer";
  // sub_steer_ = this->create_subscription<chassis_msgs::msg::SteerInfo>(
  //     steer_topic, 10,
  //     std::bind(&PlanningNode::steer_callback, this, std::placeholders::_1),
  //     GenerateSubOpt());

  // std::string vehicle_speed_topic = "/data_interface/chassis/vehicle_speed";
  // sub_vehicle_speed_ =
  //     this->create_subscription<chassis_msgs::msg::VehicleSpeedInfo>(
  //         vehicle_speed_topic, 10,
  //         std::bind(&PlanningNode::vehicle_speed_callback, this,
  //                   std::placeholders::_1),
  //         GenerateSubOpt());
  std::string chassis_info_topic = "data_interface/chassis/chassis_info";
  sub_chassis_info_ = this->create_subscription<chassis_msgs::msg::ChassisInfo>(
      chassis_info_topic, 10,
      std::bind(&PlanningNode::chassis_info_callback, this,
                std::placeholders::_1),
      GenerateSubOpt());

  std::string vehicle_body_topic = "/data_interface/chassis/vehicle_body";
  sub_vehicle_body_ =
      this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, 10,
          std::bind(&PlanningNode::vehicle_body_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // std::string gear_box_topic = "/data_interface/chassis/gear";
  // sub_gear_box_ = this->create_subscription<chassis_msgs::msg::GearBoxInfo>(
  //     gear_box_topic, 10,
  //     std::bind(&PlanningNode::gear_box_callback, this, std::placeholders::_1),
  //     GenerateSubOpt());

  // 6. Subscripte panel cmd
  std::string panel_cmd_topic = "/pnc/panel_cmd";
  sub_panel_cmd_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      panel_cmd_topic, 10,
      std::bind(&PlanningNode::panel_cmd_callback, this, std::placeholders::_1),
      GenerateSubOpt());
  // 7. Subscripte destination
  std::string routing_topic = "/map/routing";
  sub_routing_ = this->create_subscription<routing_msgs::msg::RoutingInfo>(
      routing_topic, 10,
      std::bind(&PlanningNode::routing_callback, this, std::placeholders::_1),
      GenerateSubOpt());
  
  // 8. Subscripte traffic lights
  std::string traffic_lights_topic = "/perception/nn/tlr";
  sub_traffic_lights_ = this->create_subscription<perception_nn_msgs::msg::Objects>(
    traffic_lights_topic, 10, 
    std::bind(&PlanningNode::traffic_lights_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  // 9. Subscripte lead vehicle
  // std::string lead_vehicle_topic = "/pnc/lead_vehicle";
  // sub_lead_vehicle_ = this->create_subscription<perception_nn_msgs::msg::PredictionLeadVehicle>(
  //   lead_vehicle_topic, 10, 
  //   std::bind(&PlanningNode::lead_vehilce_callback, this, std::placeholders::_1),
  //     GenerateSubOpt());

  // Create Publisher
  std::string planning_topic = "/pnc/planning";
  pub_planning_ =
      this->create_publisher<planning_msgs::msg::Planning>(planning_topic, 10);

  std::string debug_marker_topic = "/pnc/debug_marker";
  pub_debug_marker_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          debug_marker_topic, 10);

  // Create Timer
  int cycle_time = static_cast<int>(1.0 / deepway::planning::FLAGS_planning_loop_rate * 1000.0);
  static auto timer_callback_group = GenerateCallbackGroup();
  timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(cycle_time),
      std::bind(&PlanningNode::Run, this), timer_callback_group);

  InitLocalView();
  // Init planner
  planning_.Init(proto_config_file_path_);
}

void PlanningNode::InitLocalView() {
  local_view_.prediction_obstacles =
      std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.chassis_info = std::make_shared<deepway::pnc::ChassisInfo>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.trailer_detection =
      std::make_shared<deepway::pnc::TrailerDetection>();
  local_view_.em_lanes = std::make_shared<deepway::pnc::EmLanes>();
  local_view_.routing = std::make_shared<deepway::pnc::Routing>();
  local_view_.HNP_status = std::make_shared<deepway::pnc::HNPStatus>();
  local_view_.lane_change_by_paddle =
      std::make_shared<deepway::planning::LaneChangeByPaddle>();
  local_view_.traffic_lights = std::make_shared<deepway::pnc::TrafficLights>();
  local_view_.lead_vehicle = std::make_shared<deepway::pnc::LeadVehicle>();
  local_view_.follow_vehicle = std::make_shared<deepway::pnc::FollowVehicle>();
}

void PlanningNode::DeclareParameter() {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("scenario_ramp_config_file", "");
  this->declare_parameter<std::string>(
      "scenario_emergency_pull_over_config_file", "");
  this->declare_parameter<std::string>("scenario_emergency_stop_config_file",
                                       "");
  this->declare_parameter<std::string>("lane_decider_default_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
  this->declare_parameter<std::string>("pnc_map_config_file", "");

  this->declare_parameter<std::string>("pattern_autonomy_config_file", "");
  this->declare_parameter<std::string>("pattern_platoon_config_file", "");
  this->declare_parameter<std::string>("pattern_fsm_config_file", "");
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
  this->get_parameter("scenario_lane_follow_config_file",
                      scenario_lane_follow_config_file_);
  this->get_parameter("scenario_ramp_config_file",
                      scenario_ramp_config_file_);
  this->get_parameter("scenario_emergency_pull_over_config_file",
                      scenario_emergency_pull_over_config_file_);
  this->get_parameter("scenario_emergency_stop_config_file",
                      scenario_emergency_stop_config_file_);
  this->get_parameter("lane_decider_default_config_file",
                      lane_decider_default_config_file_);
  this->get_parameter("truck_config_file", truck_config_file_);
  this->get_parameter("log_dir", log_dir_);
  this->get_parameter<std::string>("pnc_map_config_file", 
      deepway::planning::FLAGS_pnc_map_config_file);

  this->get_parameter("pattern_autonomy_config_file",
                      pattern_autonomy_config_file_);
  this->get_parameter("pattern_platoon_config_file",
                      pattern_platoon_config_file_);
  this->get_parameter("pattern_fsm_config_file",
                      pattern_fsm_config_file_);
}

void PlanningNode::ResetFilePath() {
  deepway::planning::FLAGS_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  deepway::planning::FLAGS_scenario_ramp_config_file =
      scenario_ramp_config_file_;
  deepway::planning::FLAGS_scenario_emergency_pull_over_config_file =
      scenario_emergency_pull_over_config_file_;
  deepway::planning::FLAGS_scenario_emergency_stop_config_file =
      scenario_emergency_stop_config_file_;
  deepway::planning::FLAGS_lane_decider_default_config_file =
      lane_decider_default_config_file_;
  FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
  this->get_parameter("use_sim_time", FLAGS_use_sim_time);
  this->get_parameter<std::string>("pnc_map_config_file", 
      deepway::planning::FLAGS_pnc_map_config_file);

  deepway::planning::FLAGS_pattern_autonomy_config_file =
      pattern_autonomy_config_file_;
  deepway::planning::FLAGS_pattern_platoon_config_file =
      pattern_platoon_config_file_;
  deepway::planning::FLAGS_pattern_fsm_config_file =
      pattern_fsm_config_file_;
}

void PlanningNode::prediction_callback(
    const perception_em_msgs::msg::PredictionObstacles::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::prediction_obstacles_mutex);
  deepway::pnc::PredictionConversion(msg,
                                     local_view_.prediction_obstacles.get());
}

// void PlanningNode::lead_vehilce_callback(
//     const perception_em_msgs::msg::PredictionLeadVehicle::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::lead_vehicle_mutex);
//   deepway::pnc::LeadVehicleConversion(
//       msg,local_view_.lead_vehicle.get());
// }

// void PlanningNode::follow_vehicle_callback() {
//   deepway::pnc::FollowVehiclesConversion(msg,local_view_.follow_vehicle.get());
// }

void PlanningNode::trailer_detection_callback(
    const perception_em_msgs::msg::TrailerDetection::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::trailer_detection_mutex);
  deepway::pnc::TrailerDetectionConversion(msg,
                                           local_view_.trailer_detection.get());
}

void PlanningNode::emlanes_callback(
    const perception_em_msgs::msg::EmLanes::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::em_lanes_mutex);
  deepway::pnc::EmLanesConversion(msg, local_view_.em_lanes.get());
}

void PlanningNode::localization_callback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  // loc in vehicle coodinate
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::localization_mutex);
  deepway::pnc::LocalizationConversion(msg, local_view_.localization.get());
}

// void PlanningNode::brake_callback(
//     const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::chassis_info_brake_mutex);
//   deepway::pnc::BrakeInfoConversion(
//       msg, local_view_.chassis_info->mutable_brake_info());
// }

// void PlanningNode::throttle_callback(
//     const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::chassis_info_throttle_mutex);
//   deepway::pnc::ThrottleInfoConversion(
//       msg, local_view_.chassis_info->mutable_throttle_info());
// }

// void PlanningNode::steer_callback(
//     const chassis_msgs::msg::SteerInfo::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::chassis_info_steer_mutex);
//   deepway::pnc::SteerInfoConversion(
//       msg, local_view_.chassis_info->mutable_steer_info());
// }

// void PlanningNode::vehicle_speed_callback(
//     const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::chassis_info_vehiclespeed_mutex);
//   deepway::pnc::VehicleSpeedInfoConversion(
//       msg, local_view_.chassis_info->mutable_vehicle_speed_info());
// }

void PlanningNode::chassis_info_callback(
    const chassis_msgs::msg::ChassisInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_brake_mutex);
  deepway::pnc::BrakeInfoConversion(
      msg, local_view_.chassis_info->mutable_brake_info());

  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_throttle_mutex);
  deepway::pnc::ThrottleInfoConversion(
      msg, local_view_.chassis_info->mutable_throttle_info());

  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_steer_mutex);
  deepway::pnc::SteerInfoConversion(
      msg, local_view_.chassis_info->mutable_steer_info());

  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_vehiclespeed_mutex);
  deepway::pnc::VehicleSpeedInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_speed_info());

  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_gearbox_mutex);
  deepway::pnc::GearBoxInfoConversion(
      msg, local_view_.chassis_info->mutable_gear_info());
}

void PlanningNode::vehicle_body_callback(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock_veh_body(
      deepway::planning::LocalView::chassis_info_vehiclebody_mutex);
  deepway::pnc::VehicleBodyInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_body_info());

  std::unique_lock<std::shared_mutex> lock_hnp_status(
      deepway::planning::LocalView::hnp_status_mutex);
  deepway::pnc::HNPStatusConversion(msg, local_view_.HNP_status.get());
}

// void PlanningNode::gear_box_callback(
//     const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
//   std::unique_lock<std::shared_mutex> lock(
//       deepway::planning::LocalView::chassis_info_gearbox_mutex);
//   deepway::pnc::GearBoxInfoConversion(
//       msg, local_view_.chassis_info->mutable_gear_info());
// }

void PlanningNode::panel_cmd_callback(
    const geometry_msgs::msg::PoseStamped msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::routing_mutex);
  if (msg.header.frame_id == "destination") {
    common_msgs::msg::Point2D destination;
    destination.x = msg.pose.position.x;
    destination.y = msg.pose.position.y;
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  } else if (msg.header.frame_id == "lane_change") {
    // TODO(liuzhenhuan):temp function
    std::unique_lock<std::shared_mutex> lock_hnp_status(
        deepway::planning::LocalView::lane_change_by_panel_mutex);
    local_view_.lane_change_by_paddle->lane_change_trigger = true;
    local_view_.lane_change_by_paddle->lane_change_command_from_panel =
        static_cast<int>(msg.pose.position.x);
  }
}

void PlanningNode::routing_callback(const routing_msgs::msg::RoutingInfo::SharedPtr msg) {
  ADEBUG << "Receive routing message...";
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::routing_mutex);
  HeaderConversion(msg->header, local_view_.routing->mutable_header());
  if (msg->e_mercator_x != 0 || msg->e_mercator_y != 0) {
    common_msgs::msg::Point2D destination;
    destination.x = msg->e_mercator_x;
    destination.y = msg->e_mercator_y;
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  }
  if (msg->mercator_x != 0 || msg->mercator_y != 0) {
    common_msgs::msg::Point2D change_point;
    change_point.x = msg->mercator_x;
    change_point.y = msg->mercator_y;
    deepway::pnc::Point2DConversion(
        change_point, local_view_.routing->mutable_change_point());
  }
  local_view_.routing->set_direction(
      static_cast<deepway::pnc::Routing::DirectionType>(msg->direction));
  local_view_.routing->mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  local_view_.routing->mutable_link_ids()->Clear();
  for (const auto& link_id : msg->link_ids) {
    local_view_.routing->add_link_ids(std::to_string(link_id));
  }
  local_view_.routing->mutable_lane_ids()->Clear();
  for (const auto& lane_id : msg->lane_ids) {
    local_view_.routing->add_lane_ids(std::to_string(lane_id));
  }
  // ADEBUG << "Receive routing message: "
  //        << local_view_.routing->ShortDebugString();
}

void PlanningNode::traffic_lights_callback(
    const perception_nn_msgs::msg::Objects::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::traffic_lights_mutex);
  deepway::pnc::TrafficLightsConversion(msg, local_view_.traffic_lights.get());
  ADEBUG << "Receive traffic light message: "
         << local_view_.traffic_lights->ShortDebugString();
}

void PlanningNode::PublishDebugMarker() {
  auto pnc_loc = deepway::pnc::TruckStateProvider::localize_pose();
  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  //(2)refline marker
  auto reflines = deepway::planning::DataPool::Instance()->reference_lines();
  for (auto iter = reflines.begin(); iter != reflines.end(); iter++) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.1;
    ref_marker.scale.y = 0.1;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 0.5;
    ref_marker.color.g = 1.0;
    ref_marker.color.b = 0.0;
    ref_marker.color.a = 0.3f;
    const auto& ref_points = iter->reference_points();
    for (int i = 0; i < ref_points.size(); i++) {
      geometry_msgs::msg::Point point;
      point.x = ref_points[i].x();
      point.y = ref_points[i].y();
      // deepway::pnc::TransformVehicleToLocalCoord(
      //     local_view_.localization->gloal_localize().x(),
      //     local_view_.localization->gloal_localize().y(),
      //     local_view_.localization->gloal_localize().theta(), &point.x,
      //     &point.y);
      ref_marker.points.emplace_back(std::move(point));
    }
    debug_marker.markers.push_back(ref_marker);
    CalculateOverlapPoints(*iter, &debug_marker);
  }

  pub_debug_marker_->publish(debug_marker);
  deepway::planning::DataPool::Instance()->clear();
}

void PlanningNode::CalculateOverlapPoints(
    const deepway::planning::ReferenceLine& reference_line,
    visualization_msgs::msg::MarkerArray* const marker_array) {
  if (!marker_array) {
    return;
  }
  std::string id = reference_line.id();
  std::vector<double> overlaps = 
      deepway::planning::RoadTopologyHelper::Instance()->OverlapInfoRange(id);
  
  if (overlaps.empty()) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    marker.header.frame_id = "local";
  }
  //marker.header.stamp = this->get_clock()->now();
  marker.ns = "refline";
  if (marker_array->markers.empty()) {
    marker.id = 0;
  } else {
    marker.id = marker_array->markers.back().id + 1;
  }
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 0.1;
  marker.color.r = 0.8f;
  marker.color.g = 1.0;
  marker.color.b = 0.0;
  marker.color.a = 0.8f;
  
  for (const auto s : overlaps) {
    deepway::pnc::PathPoint point = reference_line.GetReferencePoint(s);
    geometry_msgs::msg::Point pt;
    pt.x = point.x();
    pt.y = point.y();
    marker.points.emplace_back(std::move(pt));
  }
  marker_array->markers.push_back(marker);
}

void PlanningNode::GetDestinationFromConfigs() {
  if (deepway::planning::FLAGS_enable_destination_configs) {
    common_msgs::msg::Point2D destination;
    destination.x = deepway::planning::FLAGS_destination_x;
    destination.y = deepway::planning::FLAGS_destination_y;
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  }
}

int PlanningNode::Run() {
  ADEBUG << "======================================================";
  GetDestinationFromConfigs();
  deepway::planning::ADCTrajectory trajectory_pb;
  planning_.Process(local_view_, &trajectory_pb);
  planning_msgs::msg::Planning planning_msg;
  deepway::pnc::PlanningConversion(trajectory_pb, &planning_msg);
  pub_planning_->publish(planning_msg);
  PublishDebugMarker();

  // TODO(liuzhenhuan):Temp lane_change_trigger function
  if (lane_change_by_paddle_flag_) {
    local_view_.lane_change_by_paddle->lane_change_trigger = false;
    lane_change_by_paddle_flag_ = false;
  }
  if (local_view_.lane_change_by_paddle->lane_change_trigger) {
    lane_change_by_paddle_flag_ = true;
  }

  ADEBUG << std::fixed << "traj_timestamp: "
         << deepway::pnc::Time::NowInDateWithSec(
                planning_msg.common_header.timestamp_sec);
  return 0;
}


#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(PlanningNode)