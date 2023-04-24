/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/interface/ros/planning_node.h"

#include <iostream>

#include "common/logger/logger.h"
#include "common/logger/glog_helper.h"
#include "common/file/file.h"

PlanningNode::PlanningNode(const std::string& name) 
    : Node(name) {
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr {
      new deepway::pnc::GlogHelper {"planning"}};
  AINFO << name << " Node Created!";
  
  // Create Subscriptions
  std::string topic1_name = "topic1";
  int queue_length = 10;
  sub_topic1_ = this->create_subscription<std_msgs::msg::String>(
      topic1_name, queue_length, std::bind(&PlanningNode::topic1_callback, this, std::placeholders::_1));
  
  // Create Publisher
  std::string pub_topic = "planning";
  pub_ = this->create_publisher<std_msgs::msg::String>(pub_topic, queue_length);
  planning_.Init(proto_config_file_path_);
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("/proto_config_file_path", proto_config_file_path_);
  this->get_parameter("/gflag_config_file_path", gflag_config_file_path_);

  proto_config_file_path_ = "/deepway/src/pnc/output/configs/planning/planning.pb.txt";
  gflag_config_file_path_ = "/deepway/src/pnc/output/configs/planning/planning.conf";
}

void PlanningNode::topic1_callback(const std_msgs::msg::String::SharedPtr topic1) {
    // transfrom ros msg to PNC proto
}

int PlanningNode::Run() {
  local_view_.prediction_obstacles = std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.chassis = std::make_shared<deepway::pnc::Chassis>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.pad_msg = std::make_shared<deepway::pnc::PadMessage>();
  planning_.Process(local_view_, ptr_trajectory_pb_);
}