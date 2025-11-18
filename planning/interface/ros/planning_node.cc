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

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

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
  std::string lead_vehicle_topic = "/perception/em/predictionleadervehicle";
  sub_lead_vehicles_ = this->create_subscription<perception_em_msgs::msg::PredictionLeadVehicles>(
    lead_vehicle_topic, 10, 
    std::bind(&PlanningNode::lead_vehilces_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  // 10. Subscribe platoon state
  std::string platoon_state_topic = "/psc/state_output";
  sub_platoon_state_ = this->create_subscription<platoon_control_msgs::msg::PlatoonState>(
          platoon_state_topic, 10,
          std::bind(&PlanningNode::platoon_state_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // 11. Subscribe vehicle mass
  std::string control_topic = "/pnc/control";
  sub_control_ = this->create_subscription<control_msgs::msg::Control>(
          control_topic, 10,
          std::bind(&PlanningNode::control_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  // Create Publisher
  std::string planning_topic = "/pnc/planning";
  pub_planning_ =
      this->create_publisher<planning_msgs::msg::Planning>(planning_topic, 10);
  
  std::string ref_lines_topic = "/pnc/ref_lines";
  pub_ref_lines_=
      this->create_publisher<planning_msgs::msg::ReferenceLines>(
          ref_lines_topic, 10);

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
  local_view_.lead_vehicles = std::make_shared<deepway::pnc::LeadVehicles>();
  local_view_.follow_vehicle = std::make_shared<deepway::pnc::FollowVehicle>();
  local_view_.platoon_state = std::make_shared<deepway::pnc::PlatoonState>();
  local_view_.control_command = std::make_shared<deepway::control::ControlCommand>();
}

void PlanningNode::DeclareParameter() {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("scenario_ramp_config_file", "");
  this->declare_parameter<std::string>("scenario_platoon_config_file", "");
  this->declare_parameter<std::string>(
      "scenario_emergency_pull_over_config_file", "");
  this->declare_parameter<std::string>("scenario_emergency_stop_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_vehicle_follow_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_adaptive_cruise_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_integrated_cruise_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_interactive_config_file", "");                                  
  this->declare_parameter<std::string>("lane_decider_default_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
  this->declare_parameter<std::string>("pnc_map_config_file", "");

  this->declare_parameter<std::string>("pattern_autonomy_config_file", "");
  this->declare_parameter<std::string>("pattern_platoon_config_file", "");
  this->declare_parameter<std::string>("pattern_level_two_plus_config_file", "");
  this->declare_parameter<std::string>("pattern_fsm_config_file", "");
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
  this->get_parameter("scenario_lane_follow_config_file",
                      scenario_lane_follow_config_file_);
  this->get_parameter("scenario_ramp_config_file", scenario_ramp_config_file_);
  this->get_parameter("scenario_platoon_config_file",
                      scenario_platoon_config_file_);
  this->get_parameter("scenario_emergency_pull_over_config_file",
                      scenario_emergency_pull_over_config_file_);
  this->get_parameter("scenario_emergency_stop_config_file",
                      scenario_emergency_stop_config_file_);
  this->get_parameter("scenario_vehicle_follow_config_file",
                      scenario_vehicle_follow_config_file_);
  this->get_parameter("scenario_adaptive_cruise_config_file",
                      scenario_adaptive_cruise_config_file_);
  this->get_parameter("scenario_integrated_cruise_config_file",
                      scenario_integrated_cruise_config_file_);
  this->get_parameter("scenario_interactive_config_file",
                      scenario_interactive_config_file_);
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
  this->get_parameter("pattern_level_two_plus_config_file",
                      pattern_level_two_plus_config_file_);
  this->get_parameter("pattern_fsm_config_file",
                      pattern_fsm_config_file_);
}

void PlanningNode::ResetFilePath() {
  deepway::planning::FLAGS_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  deepway::planning::FLAGS_scenario_ramp_config_file =
      scenario_ramp_config_file_;
  deepway::planning::FLAGS_scenario_platoon_config_file =
      scenario_platoon_config_file_;
  deepway::planning::FLAGS_scenario_emergency_pull_over_config_file =
      scenario_emergency_pull_over_config_file_;
  deepway::planning::FLAGS_scenario_emergency_stop_config_file =
      scenario_emergency_stop_config_file_;
  deepway::planning::FLAGS_scenario_vehicle_follow_config_file =
      scenario_vehicle_follow_config_file_;
  deepway::planning::FLAGS_scenario_adaptive_cruise_config_file =
      scenario_adaptive_cruise_config_file_;
  deepway::planning::FLAGS_scenario_integrated_cruise_config_file =
      scenario_integrated_cruise_config_file_;
  deepway::planning::FLAGS_scenario_interactive_config_file =    
      scenario_interactive_config_file_;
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
  deepway::planning::FLAGS_pattern_level_two_plus_config_file =
      pattern_level_two_plus_config_file_;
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

void PlanningNode::lead_vehilces_callback(
    const perception_em_msgs::msg::PredictionLeadVehicles::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::lead_vehicles_mutex);
  deepway::pnc::LeadVehiclesConversion(
      msg, local_view_.lead_vehicles.get());
}

// void PlanningNode::follow_vehicle_callback() {
//   deepway::pnc::FollowVehiclesConversion(msg,local_view_.follow_vehicle.get());
// }

void PlanningNode::platoon_state_callback(
    const platoon_control_msgs::msg::PlatoonState::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::platoon_state_mutex);
  deepway::pnc::PlatoonStateConversion(msg, local_view_.platoon_state.get());
}

void PlanningNode::control_callback(
    const control_msgs::msg::Control::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::control_mutex);
  deepway::pnc::ControlConversion(msg, local_view_.control_command.get());
}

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

void PlanningNode::chassis_info_callback(
    const chassis_msgs::msg::ChassisInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_mutex);
  deepway::pnc::BrakeInfoConversion(
      msg, local_view_.chassis_info->mutable_brake_info());
  deepway::pnc::ThrottleInfoConversion(
      msg, local_view_.chassis_info->mutable_throttle_info());
  deepway::pnc::SteerInfoConversion(
      msg, local_view_.chassis_info->mutable_steer_info());
  deepway::pnc::VehicleSpeedInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_speed_info());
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

void PlanningNode::PublishReferenceLins() {
  static uint32_t sequence_num = 0;
  planning_msgs::msg::ReferenceLines reference_lines;
  reference_lines.common_header.timestamp_sec = deepway::pnc::Time::NowInSeconds();
  reference_lines.common_header.module_name = "planning";
  reference_lines.common_header.sequence_num = sequence_num++;
  auto reflines = deepway::planning::DataPool::Instance()->reference_lines();
  for (auto iter = reflines.begin(); iter != reflines.end(); iter++) {
    planning_msgs::msg::ReferenceLine reference_line;
    reference_line.id = std::stoi(iter->id());
    if (iter->platoon_property().type == 
          deepway::planning::PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
        iter->platoon_property().type == 
          deepway::planning::PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH) {
      reference_line.type = planning_msgs::msg::ReferenceLine::LEAD_VEHICLE;
      if (deepway::planning::LeadVehicle::Instance()->is_valided() &&
          deepway::planning::LeadVehicle::Instance()->is_lane_change()) {
        if (deepway::planning::LeadVehicle::Instance()->lane_change_direction() ==
            deepway::pnc::TurnSignal::TURN_LEFT) {
          reference_line.turn_signal = common_msgs::msg::VehicleSignal::TURN_LEFT;
          reference_line.turn_point.x = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().x();
          reference_line.turn_point.y = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().y();
          reference_line.turn_theta = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().theta();
          // AERROR << "TurnSignal::TURN_LEFT";
        } else if (deepway::planning::LeadVehicle::Instance()->lane_change_direction() ==
                   deepway::pnc::TurnSignal::TURN_RIGHT) {
          reference_line.turn_signal = common_msgs::msg::VehicleSignal::TURN_RIGHT;
          reference_line.turn_point.x = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().x();
          reference_line.turn_point.y = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().y();
          reference_line.turn_theta = deepway::planning::LeadVehicle::Instance()->lane_change_start_point().theta();
          // AERROR << "TurnSignal::TURN_RIGHT";
        } else {
          reference_line.turn_signal = common_msgs::msg::VehicleSignal::TURN_NONE;
          // AERROR << "TurnSignal::TURN_NONE";
        }
      }
    } else if (iter->platoon_property().type ==
               deepway::planning::PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH) {
      reference_line.type = planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE;
    } else {
      reference_line.type = planning_msgs::msg::ReferenceLine::LANE;
    }

    const auto& ref_points = iter->reference_points();
    if (ref_points.empty()) {
      reference_line.length = 0.0;
    } else {
      reference_line.length = ref_points.back().s() - ref_points.front().s();
    }
    common_msgs::msg::Point2D point;
    for (int i = 0; i < ref_points.size(); i++) {
      point.x = ref_points[i].x();
      point.y = ref_points[i].y();
      reference_line.reference_points.emplace_back(point);
    }

    CalculateOverlapPoints(*iter, &reference_line);
    reference_lines.reference_lines.emplace_back(std::move(reference_line));
  }

  pub_ref_lines_->publish(reference_lines);
  deepway::planning::DataPool::Instance()->clear();
}

void PlanningNode::CalculateOverlapPoints(
    const deepway::planning::ReferenceLine& reference_line,
    planning_msgs::msg::ReferenceLine* const ref_line) {
  if (!ref_line) {
    return;
  }

  std::string id = reference_line.id();
  std::vector<double> overlaps = 
      deepway::planning::RoadTopologyHelper::Instance()->OverlapInfoRange(id);
  
  if (overlaps.empty()) {
    return;
  }

  for (const auto s : overlaps) {
    deepway::pnc::PathPoint point = reference_line.GetReferencePoint(s);
    common_msgs::msg::Point2D pt;
    pt.x = point.x();
    pt.y = point.y();
    ref_line->overlape_points.emplace_back(std::move(pt));
  }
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
  trajectory_pb.mutable_header()->set_version(VERSION);
  planning_.Process(local_view_, &trajectory_pb);
  planning_msgs::msg::Planning planning_msg;
  deepway::pnc::PlanningConversion(trajectory_pb, &planning_msg);
  pub_planning_->publish(planning_msg);
  PublishReferenceLins();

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