/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/interface/ros/planning_node.h"

#include <chrono>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "pnc_map/hdmap_server/hdmap_server.h"

PlanningNode::PlanningNode(const std::string& name) : Node(name) {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr{
      new deepway::pnc::GlogHelper{"planning"}};
  AINFO << name << " Node Created!";

  // TODO(zhubing, ronglei): move to a seprated module for simulating EMLane,
  //  and relative code in pnc_map should be move, after EMLane interface
  //  defined.
  // Load and Init HDMap
  auto hdmap_server = deepway::pnc_map::HDMapServer::GetInstance();
  if (!hdmap_server ||
      !hdmap_server->InitHDMap(FLAGS_hdmap_config_file.c_str())) {
    AERROR << "HDMap init failed !";
  }

  // Create Subscriptions
  // 1. Subscripte prediction
  std::string prediction_topic = "/em/prediction";
  sub_prediction_ =
      this->create_subscription<perception_msgs::msg::PredictionObstacles>(
          prediction_topic, 1,
          std::bind(&PlanningNode::prediction_callback, this,
                    std::placeholders::_1));

  // 2. Subscripte trailer detection
  std::string trailer_detection_topic = "/em/trailer_angle";
  sub_trailer_detection_ =
      this->create_subscription<perception_msgs::msg::TrailerDetection>(
          trailer_detection_topic, 1,
          std::bind(&PlanningNode::trailer_detection_callback, this,
                    std::placeholders::_1));

  // 3. Subscripte em lanes
  std::string emlanes_topic = "/em/emlanes";
  sub_emlanes_ = this->create_subscription<perception_msgs::msg::EmLanes>(
      emlanes_topic, 1,
      std::bind(&PlanningNode::emlanes_callback, this, std::placeholders::_1));

  // 4. Subscripte localization
  std::string localization_topic = "/localization/output";
  sub_localization_ =
      this->create_subscription<localization_msgs::msg::LocalizeOutput>(
          localization_topic, 1,
          std::bind(&PlanningNode::localization_callback, this,
                    std::placeholders::_1));

  // 5. Subscripte chassis
  std::string brake_topic = "/chassis/brake";
  sub_brake_ = this->create_subscription<chassis_msgs::msg::BrakeInfo>(
      brake_topic, 1,
      std::bind(&PlanningNode::brake_callback, this, std::placeholders::_1));

  std::string throttle_topic = "/chassis/throttle";
  sub_throttle_ = this->create_subscription<chassis_msgs::msg::ThrottleInfo>(
      throttle_topic, 1,
      std::bind(&PlanningNode::throttle_callback, this, std::placeholders::_1));

  std::string steer_topic = "/chassis/steer";
  sub_steer_ = this->create_subscription<chassis_msgs::msg::SteerInfo>(
      steer_topic, 1,
      std::bind(&PlanningNode::steer_callback, this, std::placeholders::_1));

  std::string vehicle_speed_topic = "/chassis/vehicle_speed";
  sub_vehicle_speed_ =
      this->create_subscription<chassis_msgs::msg::VehicleSpeedInfo>(
          vehicle_speed_topic, 1,
          std::bind(&PlanningNode::vehicle_speed_callback, this,
                    std::placeholders::_1));

  std::string vehicle_body_topic = "/chassis/vehicle_body";
  sub_vehicle_body_ =
      this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, 1,
          std::bind(&PlanningNode::vehicle_body_callback, this,
                    std::placeholders::_1));

  std::string gear_box_topic = "/chassis/gear";
  sub_gear_box_ = this->create_subscription<chassis_msgs::msg::GearBoxInfo>(
      gear_box_topic, 1,
      std::bind(&PlanningNode::gear_box_callback, this, std::placeholders::_1));

  // 6. Subscripte destination
  std::string destination_topic = "/pnc/destination";
  sub_destination_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      destination_topic, 1,
      std::bind(&PlanningNode::destination_callback, this,
                std::placeholders::_1));

  // Create Publisher
  std::string planning_topic = "/pnc/planning";
  pub_planning_ =
      this->create_publisher<planning_msgs::msg::Planning>(planning_topic, 10);

  // Create Timer
  timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                   std::bind(&PlanningNode::Run, this));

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
}

void PlanningNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
}

void PlanningNode::prediction_callback(
    const perception_msgs::msg::PredictionObstacles::SharedPtr msg) {
  AINFO << "predicition obj  cb";

  deepway::pnc::PredictionConversion(msg,
                                     local_view_.prediction_obstacles.get());
}

void PlanningNode::trailer_detection_callback(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg) {
  AINFO << "trailer pose cb";

  deepway::pnc::TrailerDetectionConversion(msg,
                                           local_view_.trailer_detection.get());
}

void PlanningNode::emlanes_callback(
    const perception_msgs::msg::EmLanes::SharedPtr msg) {
  deepway::pnc::EmLanesConversion(msg, local_view_.em_lanes.get());
}

void PlanningNode::localization_callback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  deepway::pnc::LocalizationConversion(msg, local_view_.localization.get());
}

void PlanningNode::brake_callback(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  AINFO << "brake cb";
  deepway::pnc::BrakeInfoConversion(
      msg, local_view_.chassis_info->mutable_brake_info());
}

void PlanningNode::throttle_callback(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
  AINFO << "thro cb";

  deepway::pnc::ThrottleInfoConversion(
      msg, local_view_.chassis_info->mutable_throttle_info());
}

void PlanningNode::steer_callback(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg) {
  AINFO << "steer cb";

  deepway::pnc::SteerInfoConversion(
      msg, local_view_.chassis_info->mutable_steer_info());
}

void PlanningNode::vehicle_speed_callback(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
  AINFO << "vehicle speed cb";

  deepway::pnc::VehicleSpeedInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_speed_info());
}

void PlanningNode::vehicle_body_callback(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  AINFO << "vehicle body cb";

  deepway::pnc::VehicleBodyInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_body_info());
}

void PlanningNode::gear_box_callback(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
  AINFO << "gear cb";

  deepway::pnc::GearBoxInfoConversion(
      msg, local_view_.chassis_info->mutable_gear_info());
}

void PlanningNode::destination_callback(
    const geometry_msgs::msg::PoseStamped msg) {
  AINFO << "des cb";

  common_msgs::msg::Point2D destination;
  destination.x = msg.pose.position.x;
  destination.y = msg.pose.position.y;
  deepway::pnc::Point2DConversion(destination,
                                  local_view_.routing->mutable_destination());
}

int PlanningNode::Run() {
  deepway::planning::ADCTrajectory trajectory_pb;
  planning_.Process(local_view_, &trajectory_pb);
  planning_msgs::msg::Planning planning_msg;
  deepway::pnc::PlanningConversion(trajectory_pb, &planning_msg);
  pub_planning_->publish(planning_msg);
  return 0;
}
