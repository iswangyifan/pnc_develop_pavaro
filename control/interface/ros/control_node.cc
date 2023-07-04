/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/control_node.h"

#include "common/file/file.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"

void ControlNode::LoadYamlConfig() {
  //   this->get_parameter("/proto_config_file_path", proto_config_file_path_);
  //   this->get_parameter("/gflag_config_file_path", gflag_config_file_path_);

  //   proto_config_file_path_ =
  //       "/deepway/src/pnc/output/configs/control/control.pb.txt";
  //   gflag_config_file_path_ =
  //       "/deepway/src/pnc/output/configs/control/control.conf";
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
}

ControlNode::ControlNode(const std::string name) : Node(name) {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");

  LoadYamlConfig();
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);

  static std::shared_ptr<deepway::pnc::GlogHelper> control_log_ptr{
      new deepway::pnc::GlogHelper{"Control"}};
  AINFO << name << " Node Created!";
}

void ControlNode::GetTrajectory(
    const std_msgs::msg::String::SharedPtr trajectory_reader_) {}

void ControlNode::GetLocalization(
    const std_msgs::msg::String::SharedPtr localization_reader_) {}

void ControlNode::GetChassis(
    const std_msgs::msg::String::SharedPtr chassis_reader_) {}

void ControlNode::GetPad(const std_msgs::msg::String::SharedPtr pad_reader_) {}

bool ControlNode::Init() {
  // Create Subscriptions
  std::string trajectory_topic = "TrajectoryTopic";
  int queue_length_01 = 10;
  trajectory_reader_ = this->create_subscription<std_msgs::msg::String>(
      trajectory_topic, queue_length_01,
      std::bind(&ControlNode::GetTrajectory, this, std::placeholders::_1));

  std::string localization_topic = "LocalizationTopic";
  int queue_length_02 = 10;
  localization_reader_ = this->create_subscription<std_msgs::msg::String>(
      localization_topic, queue_length_02,
      std::bind(&ControlNode::GetLocalization, this, std::placeholders::_1));

  std::string chassis_topic = "ChassisTopic";
  int queue_length_03 = 10;
  chassis_reader_ = this->create_subscription<std_msgs::msg::String>(
      chassis_topic, queue_length_03,
      std::bind(&ControlNode::GetChassis, this, std::placeholders::_1));

  std::string pad_topic = "PadTopic";
  int queue_length_04 = 10;
  pad_reader_ = this->create_subscription<std_msgs::msg::String>(
      pad_topic, queue_length_04,
      std::bind(&ControlNode::GetPad, this, std::placeholders::_1));

  // Create Publisher
  std::string control_topic = "ControlCommandTopic";
  int control_topic_queue_length = 10;
  control_writer_ = this->create_publisher<std_msgs::msg::String>(
      control_topic, control_topic_queue_length);

  // Control class init
  if (!control_.Init(proto_config_file_path_)) {
    AERROR << " Control::control_.Init() Failed!";
    return false;
  }
  AINFO << "ControlNode::Init() success. ";

  // --------------------for tasks debug--------------------
  deepway::pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
      "adc_trajectory.pb.txt",
      &trajectory_);
  deepway::pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
      "localization.pb.txt",
      &localization_);
  deepway::pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/chassis.pb.txt",
      &chassis_);

  local_view_.trajectory =
      std::make_shared<deepway::planning::ADCTrajectory>(trajectory_);
  local_view_.localization =
      std::make_shared<deepway::pnc::Localization>(localization_);
  local_view_.chassis = std::make_shared<deepway::pnc::Chassis>(chassis_);
  local_view_.pad_msg = std::make_shared<deepway::pnc::PadMessage>();

  // --------------------for tasks debug--------------------

  return true;
}

int ControlNode::Run() {
  double start_time = deepway::pnc::Time::NowInSeconds();
  // read...
  // local_view_.trajectory =
  // std::make_shared<deepway::planning::ADCTrajectory>();
  // local_view_.localization =
  // std::make_shared<deepway::pnc::Localization>(); local_view_.chassis =
  // std::make_shared<deepway::pnc::Chassis>(); local_view_.pad_msg =
  // std::make_shared<deepway::pnc::PadMessage>();

  control_.Proc(local_view_, &control_command_);

  // write...
  AINFO << "ControlNode nums: " << num_;
  double delta_time = deepway::pnc::Time::NowInSeconds() - start_time;
  if (delta_time > 0.004) {
    AERROR << "ControlNode time out :" << delta_time;
  }

    AINFO << "ControlNode time :" << delta_time;

  return ++num_;
}
