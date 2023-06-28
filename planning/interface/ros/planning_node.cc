/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/interface/ros/planning_node.h"

#include <chrono>
#include <iostream>

#include "common/logger/logger.h"
#include "common/logger/glog_helper.h"
#include "common/file/file.h"
#include "pnc_map/hdmap_server/hdmap_server.h"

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

  //Load and Init HDMap
  auto hdmap_server = deepway::pnc_map::HDMapServer::GetInstance();
  if (!hdmap_server || !hdmap_server->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
    AERROR << "HDMap init failed !";
  }
  
  // Create Subscriptions
  std::string topic1_name = "topic1";
  int queue_length = 10;
  sub_topic1_ = this->create_subscription<std_msgs::msg::String>(
      topic1_name, queue_length, std::bind(&PlanningNode::topic1_callback, this, std::placeholders::_1));
  
  // Create Publisher
  std::string pub_topic = "planning";
  pub_ = this->create_publisher<std_msgs::msg::String>(pub_topic, queue_length);
  planning_.Init(proto_config_file_path_);

  // Create Timer
  timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&PlanningNode::Run, this));
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
}

void PlanningNode::topic1_callback(const std_msgs::msg::String::SharedPtr topic1) {
    // transfrom ros msg to PNC proto
}

int PlanningNode::Run() {
  local_view_.prediction_obstacles = std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.chassis = std::make_shared<deepway::pnc::Chassis>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.pad_msg = std::make_shared<deepway::pnc::PadMessage>();
  local_view_.trailer_detection = std::make_shared<deepway::pnc::TrailerDetection>();
  planning_.Process(local_view_, &ptr_trajectory_pb_);
}
