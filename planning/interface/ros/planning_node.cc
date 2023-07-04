/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/interface/ros/planning_node.h"

#include <chrono>

#include "common/logger/logger.h"
#include "common/logger/glog_helper.h"
#include "common/file/file.h"
#include "pnc_map/hdmap_server/hdmap_server.h"
#include "planning/interface/ros/message_conversion/chassis_conversion.h"
#include "planning/interface/ros/message_conversion/localization_conversion.h"
#include "planning/interface/ros/message_conversion/pad_conversion.h"
#include "planning/interface/ros/message_conversion/planning_conversion.h"
#include "planning/interface/ros/message_conversion/prediction_conversion.h"
#include "planning/interface/ros/message_conversion/trailer_detection_conversion.h"

PlanningNode::PlanningNode(const std::string& name) 
    : Node(name) {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr {
      new deepway::pnc::GlogHelper {"planning"}};
  AINFO << name << " Node Created!";

  //TODO(zhubing, ronglei): move to a seprated module for simulating EMLane,
  // and relative code in pnc_map should be move, after EMLane interface defined.
  //Load and Init HDMap
  auto hdmap_server = deepway::pnc_map::HDMapServer::GetInstance();
  if (!hdmap_server || 
      !hdmap_server->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
    AERROR << "HDMap init failed !";
  }
  
  // Create Subscriptions
  constexpr int queue_length = 10;
  // 1. Subscripte prediction
  std::string prediction_topic = "/perception/prediciton";
  sub_prediciton_ = this->create_subscription<
      perception_msgs::msg::PredictionObstacles>(
      prediction_topic, queue_length, 
      std::bind(&PlanningNode::prediction_callback, this, std::placeholders::_1));

  // 2. Subscripte trailer detection
  std::string trailer_detection_topic = "/perception/trailer";
  sub_trailer_detection_ = this->create_subscription<
      perception_msgs::msg::TrailerDetection>(
      trailer_detection_topic, queue_length, 
      std::bind(&PlanningNode::trailer_detection_callback, this, std::placeholders::_1));

  // 3. Subscripte localization
  std::string localization_topic = "/localization/pose";
  sub_localization_ = this->create_subscription<
      localization_msgs::msg::Localization>(
      localization_topic, queue_length, 
      std::bind(&PlanningNode::localization_callback, this, std::placeholders::_1));

  // 4. Subscripte chassis
  std::string chassis_topic = "/canbus/chassis";
  sub_chassis_ = this->create_subscription<chassis_msgs::msg::Chassis>(
      chassis_topic, queue_length, 
      std::bind(&PlanningNode::chassis_callback, this, std::placeholders::_1));

  // 5. Subscripte pad
  std::string pad_topic = "/hmi/pad";
  sub_pad_ = this->create_subscription<pad_msgs::msg::Pad>(
      pad_topic, queue_length, 
      std::bind(&PlanningNode::pad_callback, this, std::placeholders::_1));
  
  // Create Publisher
  std::string planning_topic = "/pnc/planning";
  pub_planning_ = this->create_publisher<planning_msgs::msg::Planning>(
      planning_topic, queue_length);

  // Create Timer
  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&PlanningNode::Run, this));

  InitLocalView();
  // Init planner
  planning_.Init(proto_config_file_path_);
}

void PlanningNode::InitLocalView() {
  local_view_.prediction_obstacles = 
      std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.chassis = std::make_shared<deepway::pnc::Chassis>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.pad_msg = std::make_shared<deepway::pnc::PadMessage>();
  local_view_.trailer_detection = 
      std::make_shared<deepway::pnc::TrailerDetection>();
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
}

void PlanningNode::prediction_callback(
    const perception_msgs::msg::PredictionObstacles::SharedPtr msg) {
  PredictionConversion(msg, local_view_.prediction_obstacles.get());
}

void PlanningNode::trailer_detection_callback(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg) {
  TrailerDetectionConversion(msg, local_view_.trailer_detection.get());
}

void PlanningNode::localization_callback(
    const localization_msgs::msg::Localization::SharedPtr msg) {
  LocalizationConversion(msg, local_view_.localization.get());
}

void PlanningNode::chassis_callback(
    const chassis_msgs::msg::Chassis::SharedPtr msg) {
  ChassisConversion(msg, local_view_.chassis.get());
}

void PlanningNode::pad_callback(
    const pad_msgs::msg::Pad::SharedPtr msg) {
  PadConversion(msg, local_view_.pad_msg.get());
}

int PlanningNode::Run() {
  deepway::planning::ADCTrajectory trajectory_pb;
  planning_.Process(local_view_, &trajectory_pb);
  planning_msgs::msg::Planning planning_msg;
  PlanningConversion(trajectory_pb, &planning_msg);
  pub_planning_->publish(planning_msg);
  return 0;
}
