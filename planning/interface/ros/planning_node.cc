/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/interface/ros/planning_node.h"

#include <chrono>
#include <iostream>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "pnc_map/data_pool.h"
#include "std_msgs/msg/color_rgba.hpp"
#include "tf2/LinearMath/Quaternion.h"

PlanningNode::PlanningNode(const std::string& name) : Node(name) {
  DeclareParameter();
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  ResetFilePath();
  static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr{
      new deepway::pnc::GlogHelper{"planning"}};
  AINFO << name << " Node Created!";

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
  std::string trailer_detection_topic = "/perception/em/trailer_angle";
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
  std::string brake_topic = "/data_interface/chassis/brake";
  sub_brake_ = this->create_subscription<chassis_msgs::msg::BrakeInfo>(
      brake_topic, 10,
      std::bind(&PlanningNode::brake_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  std::string throttle_topic = "/data_interface/chassis/throttle";
  sub_throttle_ = this->create_subscription<chassis_msgs::msg::ThrottleInfo>(
      throttle_topic, 10,
      std::bind(&PlanningNode::throttle_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  std::string steer_topic = "/data_interface/chassis/steer";
  sub_steer_ = this->create_subscription<chassis_msgs::msg::SteerInfo>(
      steer_topic, 10,
      std::bind(&PlanningNode::steer_callback, this, std::placeholders::_1),
      GenerateSubOpt());

  std::string vehicle_speed_topic = "/data_interface/chassis/vehicle_speed";
  sub_vehicle_speed_ =
      this->create_subscription<chassis_msgs::msg::VehicleSpeedInfo>(
          vehicle_speed_topic, 10,
          std::bind(&PlanningNode::vehicle_speed_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  std::string vehicle_body_topic = "/data_interface/chassis/vehicle_body";
  sub_vehicle_body_ =
      this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, 10,
          std::bind(&PlanningNode::vehicle_body_callback, this,
                    std::placeholders::_1),
          GenerateSubOpt());

  std::string gear_box_topic = "/data_interface/chassis/gear";
  sub_gear_box_ = this->create_subscription<chassis_msgs::msg::GearBoxInfo>(
      gear_box_topic, 10,
      std::bind(&PlanningNode::gear_box_callback, this, std::placeholders::_1),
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

  // Create Publisher
  std::string planning_topic = "/pnc/planning";
  pub_planning_ =
      this->create_publisher<planning_msgs::msg::Planning>(planning_topic, 10);

  std::string debug_marker_topic = "/pnc/debug_marker";
  pub_debug_marker_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          debug_marker_topic, 10);

  // Create Timer
  static auto timer_callback_group = GenerateCallbackGroup();
  timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(100),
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
      std::make_shared<deepway::planning::Lane_Change_By_Paddle>();
}

void PlanningNode::DeclareParameter() {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("scenario_road_change_config_file", "");
  this->declare_parameter<std::string>(
      "scenario_emergency_pull_over_config_file", "");
  this->declare_parameter<std::string>("scenario_emergency_stop_config_file",
                                       "");
  this->declare_parameter<std::string>("lane_decider_default_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
  this->get_parameter("scenario_lane_follow_config_file",
                      scenario_lane_follow_config_file_);
  this->get_parameter("scenario_road_change_config_file",
                      scenario_road_change_config_file_);
  this->get_parameter("scenario_emergency_pull_over_config_file",
                      scenario_emergency_pull_over_config_file_);
  this->get_parameter("scenario_emergency_stop_config_file",
                      scenario_emergency_stop_config_file_);
  this->get_parameter("lane_decider_default_config_file",
                      lane_decider_default_config_file_);
  this->get_parameter("truck_config_file", truck_config_file_);
  this->get_parameter("log_dir", log_dir_);
}

void PlanningNode::ResetFilePath() {
  deepway::planning::FLAGS_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  deepway::planning::FLAGS_scenario_road_change_config_file =
      scenario_road_change_config_file_;
  deepway::planning::FLAGS_scenario_emergency_pull_over_config_file =
      scenario_emergency_pull_over_config_file_;
  deepway::planning::FLAGS_scenario_emergency_stop_config_file =
      scenario_emergency_stop_config_file_;
  deepway::planning::FLAGS_lane_decider_default_config_file =
      lane_decider_default_config_file_;
  deepway::pnc::FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
  this->get_parameter("use_sim_time", deepway::pnc::FLAGS_use_sim_time);
}

void PlanningNode::prediction_callback(
    const perception_em_msgs::msg::PredictionObstacles::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::prediction_obstacles_mutex);
  deepway::pnc::PredictionConversion(msg,
                                     local_view_.prediction_obstacles.get());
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

void PlanningNode::brake_callback(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_brake_mutex);
  deepway::pnc::BrakeInfoConversion(
      msg, local_view_.chassis_info->mutable_brake_info());
}

void PlanningNode::throttle_callback(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_throttle_mutex);
  deepway::pnc::ThrottleInfoConversion(
      msg, local_view_.chassis_info->mutable_throttle_info());
}

void PlanningNode::steer_callback(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_steer_mutex);
  deepway::pnc::SteerInfoConversion(
      msg, local_view_.chassis_info->mutable_steer_info());
}

void PlanningNode::vehicle_speed_callback(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_vehiclespeed_mutex);
  deepway::pnc::VehicleSpeedInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_speed_info());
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

void PlanningNode::gear_box_callback(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_gearbox_mutex);
  deepway::pnc::GearBoxInfoConversion(
      msg, local_view_.chassis_info->mutable_gear_info());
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
        msg.pose.position.x;
  }
}

void PlanningNode::routing_callback(const routing_msgs::msg::RoutingInfo msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::routing_mutex);
  if (msg.e_mercator_x != 0 || msg.e_mercator_y != 0) {
    common_msgs::msg::Point2D destination;
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  }
  if (msg.mercator_x != 0 || msg.mercator_y != 0) {
    common_msgs::msg::Point2D change_point;
    change_point.x = msg.mercator_x;
    change_point.y = msg.mercator_y;
    deepway::pnc::Point2DConversion(
        change_point, local_view_.routing->mutable_change_point());
  }
  local_view_.routing->set_direction(static_cast<uint32_t>(msg.direction));
  local_view_.routing->mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  ADEBUG << "Receive routing message: "
         << local_view_.routing->ShortDebugString();
}

void PlanningNode::PublishDebugMarker(
    const planning_msgs::msg::Planning& traj) {
  auto pnc_loc = deepway::pnc::TruckStateProvider::localize_pose();
  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);
  //(1)traj marker
  visualization_msgs::msg::Marker traj_marker;
  traj_marker.header.frame_id = "vehicle";
  // traj_marker.header.stamp = this->get_clock()->now();
  traj_marker.ns = "traj";
  if (debug_marker.markers.empty()) {
    traj_marker.id = 0;
  } else {
    traj_marker.id = debug_marker.markers.back().id + 1;
  }
  traj_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  traj_marker.action = visualization_msgs::msg::Marker::ADD;
  traj_marker.scale.x = 1.5;
  traj_marker.scale.y = 1.5;
  traj_marker.color.r = 1.0;
  traj_marker.color.g = 0.0;
  traj_marker.color.b = 0.0;
  traj_marker.color.a = 1.0;
  for (int i = 0; i < traj.trajectory_point.size(); i++) {
    geometry_msgs::msg::Point point;
    point.x = traj.trajectory_point[i].path_point.x;
    point.y = traj.trajectory_point[i].path_point.y;
    // deepway::pnc::TransformVehicleToLocalCoord(
    //     pnc_loc.x, pnc_loc.y, pnc_loc.heading, &point.x, &point.y);
    traj_marker.points.emplace_back(std::move(point));
    std_msgs::msg::ColorRGBA color;
    static const double max_v_threshold = 28.0;
    static const double min_v_threshold = 1.0;
    double val = std::max(std::min(traj.trajectory_point[i].v, max_v_threshold),
                          min_v_threshold);
    double rate =
        1.0 - (val - min_v_threshold) / (max_v_threshold - min_v_threshold);
    deepway::pnc::ColorBar::Instance()->GetRGBRate(rate, &(color.r), &(color.g),
                                                   &(color.b));
    color.a = 0.5;
    traj_marker.colors.push_back(std::move(color));
  }
  debug_marker.markers.push_back(traj_marker);

  //(2)refline marker
  auto reflines = deepway::pnc_map::DataPool::Instance()->reference_lines();
  for (auto iter = reflines.begin(); iter != reflines.end(); iter++) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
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
    ref_marker.color.a = 0.3;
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
  }
  //(3) parking space polygon marker
  if (traj.parking_space.id >= 0) {
    AERROR << "Parking space polygon marker";
    visualization_msgs::msg::Marker parking_marker;
    parking_marker.header.frame_id = "vehicle";
    parking_marker.ns = "parking_space";
    if (debug_marker.markers.empty()) {
      parking_marker.id = 0;
    } else {
      parking_marker.id = debug_marker.markers.back().id + 1;
    }
    parking_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    parking_marker.action = visualization_msgs::msg::Marker::ADD;
    parking_marker.scale.x = 0.3;
    parking_marker.scale.y = 0.3;
    parking_marker.scale.z = 0.3;
    parking_marker.color.b = 0.3;
    parking_marker.color.g = 1.0;
    parking_marker.color.r = 0.3;
    parking_marker.color.a = 0.5;

    for (int i = 0; i < traj.parking_space.polygon.size(); i++) {
      geometry_msgs::msg::Point point;
      point.x = traj.parking_space.polygon[i].x;
      point.y = traj.parking_space.polygon[i].y;
      AERROR << "point " << point.x << " " << point.y;
      parking_marker.points.emplace_back(std::move(point));
    }
    if (!parking_marker.points.empty()) {
      parking_marker.points.emplace_back(parking_marker.points.front());
    }

    debug_marker.markers.push_back(parking_marker);
  }

  //(4)virtual wall
  for (const auto& obs_decision : traj.obstalce_decision) {
    // virtual wall
    visualization_msgs::msg::Marker wall_marker;
    wall_marker.header.frame_id = "vehicle";
    wall_marker.ns = "virtual_wall";
    if (debug_marker.markers.empty()) {
      wall_marker.id = 0;
    } else {
      wall_marker.id = debug_marker.markers.back().id + 1;
    }
    wall_marker.type = visualization_msgs::msg::Marker::CUBE;
    wall_marker.action = visualization_msgs::msg::Marker::ADD;
    wall_marker.pose.position.x = obs_decision.fence_point.x;
    wall_marker.pose.position.y = obs_decision.fence_point.y;
    wall_marker.pose.position.z = obs_decision.fence_point.z;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obs_decision.fence_heading);
    wall_marker.pose.orientation.x = temp_qua.x();
    wall_marker.pose.orientation.y = temp_qua.y();
    wall_marker.pose.orientation.z = temp_qua.z();
    wall_marker.pose.orientation.w = temp_qua.w();
    wall_marker.scale.x = 0.2;
    wall_marker.scale.y = 6;
    wall_marker.scale.z = 4;
    wall_marker.color.a = 0.4;
    if (obs_decision.decision_type == 0) {
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 1) {
      // STOP
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 2) {
      // FOLLOW
      wall_marker.color.r = 0.0;
      wall_marker.color.g = 1.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 3) {
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 4) {
      // OVERTAKE
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 1.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 5) {
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else {
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    }
    debug_marker.markers.push_back(wall_marker);

    // info
    visualization_msgs::msg::Marker info_text;
    info_text.header.frame_id = "vehicle";
    info_text.ns = "virtual_wall_info";
    if (debug_marker.markers.empty()) {
      info_text.id = 0;
    } else {
      info_text.id = debug_marker.markers.back().id + 1;
    }
    info_text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    info_text.action = visualization_msgs::msg::Marker::ADD;
    info_text.scale.x = 0.1;
    info_text.scale.y = 1;
    info_text.scale.z = 1;
    info_text.color.r = 1.0;
    info_text.color.g = 1.0;
    info_text.color.b = 1.0;
    info_text.color.a = 0.4;
    info_text.pose.position.x = obs_decision.fence_point.x;
    info_text.pose.position.y = obs_decision.fence_point.y;
    info_text.pose.position.z = obs_decision.fence_point.z + 2.2;
    std::string decision_info = "";
    if (obs_decision.decision_type == 0) {
      decision_info = "IGNORE";
    } else if (obs_decision.decision_type == 1) {
      decision_info = "STOP";
    } else if (obs_decision.decision_type == 2) {
      decision_info = "FOLLOW";
    } else if (obs_decision.decision_type == 3) {
      decision_info = "YIELD";
    } else if (obs_decision.decision_type == 4) {
      decision_info = "OVERTAKE";
    } else if (obs_decision.decision_type == 5) {
      decision_info = "NUDGE";
    } else {
      decision_info = "UNKNOWN";
    }
    info_text.text = decision_info;

    debug_marker.markers.push_back(info_text);
  }

  pub_debug_marker_->publish(debug_marker);
  deepway::pnc_map::DataPool::Instance()->clear();
}

int PlanningNode::Run() {
  ADEBUG
      << "==================================================================="
         "=============";
  deepway::planning::ADCTrajectory trajectory_pb;
  planning_.Process(local_view_, &trajectory_pb);
  planning_msgs::msg::Planning planning_msg;
  deepway::pnc::PlanningConversion(trajectory_pb, &planning_msg);
  pub_planning_->publish(planning_msg);
  PublishDebugMarker(planning_msg);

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
                planning_msg.header.timestamp_sec);
  return 0;
}
