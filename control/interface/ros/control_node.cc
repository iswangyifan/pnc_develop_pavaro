/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/control_node.h"

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "tf2/utils.h"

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

  Init();
  tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void ControlNode::GetTrajectory(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "Trajectory message received. ");

  // convert msg to trajectory of local view
  // local_view_.trajectory = ;
}

void ControlNode::GetLocalization(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "Localization message received. ");

  // convert msg to localization of local view
  // local_view_.localization =
}

void ControlNode::GetBrakeInfo(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "BrakeInfo message received. ");

  // convert msg to chassis of local view
  // local_view_.chassis =
}

void ControlNode::GetGearBoxInfo(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {}
void ControlNode::GetThrottleInfo(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {}
void ControlNode::GetSteerInfo(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg) {}
void ControlNode::GetVehicleSpeedInfo(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {}
void ControlNode::GetWheelSpeedInfo(
    const chassis_msgs::msg::WheelSpeedInfo::SharedPtr msg) {}
void ControlNode::GetVehicleBodyInfo(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {}

void ControlNode::GetTrailerDetectionInfo(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg) {}

void ControlNode::GetPad(const std_msgs::msg::String::SharedPtr msg) {}

bool ControlNode::Init() {
  // Create Subscriptions
  const std::string trajectory_topic = "/pnc/planning";
  int trajectory_qos = 10;
  trajectory_reader_ = this->create_subscription<planning_msgs::msg::Planning>(
      trajectory_topic, trajectory_qos,
      std::bind(&ControlNode::GetTrajectory, this, std::placeholders::_1));

  const std::string localization_topic = "/localization/output";
  int localization_qos = 10;
  localization_reader_ =
      this->create_subscription<localization_msgs::msg::LocalizeOutput>(
          localization_topic, localization_qos,
          std::bind(&ControlNode::GetLocalization, this,
                    std::placeholders::_1));

  const std::string brake_topic = "/chassis/brake";
  int brake_qos = 10;
  brake_reader_ = this->create_subscription<chassis_msgs::msg::BrakeInfo>(
      brake_topic, brake_qos,
      std::bind(&ControlNode::GetBrakeInfo, this, std::placeholders::_1));
  ////---------------------------------------
  const std::string gear_box_topic = "/chassis/gear";
  int gear_box_qos = 10;
  gear_box_reader_ = this->create_subscription<chassis_msgs::msg::GearBoxInfo>(
      gear_box_topic, gear_box_qos,
      std::bind(&ControlNode::GetGearBoxInfo, this, std::placeholders::_1));

  const std::string throttle_topic = "/chassis/throttle";
  int throttle_qos = 10;
  throttle_reader_ = this->create_subscription<chassis_msgs::msg::ThrottleInfo>(
      throttle_topic, throttle_qos,
      std::bind(&ControlNode::GetThrottleInfo, this, std::placeholders::_1));

  const std::string steer_topic = "/chassis/steer";
  int steer_qos = 10;
  steer_reader_ = this->create_subscription<chassis_msgs::msg::SteerInfo>(
      steer_topic, steer_qos,
      std::bind(&ControlNode::GetSteerInfo, this, std::placeholders::_1));

  const std::string vehicle_speed_topic = "/chassis/vehicle_speed";
  int vehicle_speed_qos = 10;
  vehicle_speed_reader_ =
      this->create_subscription<chassis_msgs::msg::VehicleSpeedInfo>(
          vehicle_speed_topic, vehicle_speed_qos,
          std::bind(&ControlNode::GetVehicleSpeedInfo, this,
                    std::placeholders::_1));

  const std::string wheel_speed_topic = "/chassis/wheel_speed";
  int wheel_speed_qos = 10;
  wheel_speed_reader_ =
      this->create_subscription<chassis_msgs::msg::WheelSpeedInfo>(
          wheel_speed_topic, wheel_speed_qos,
          std::bind(&ControlNode::GetWheelSpeedInfo, this,
                    std::placeholders::_1));

  const std::string vehicle_body_topic = "/chassis/vehicle_body";
  int vehicle_body_qos = 10;
  vehicle_body_reader_ =
      this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, vehicle_body_qos,
          std::bind(&ControlNode::GetVehicleBodyInfo, this,
                    std::placeholders::_1));

  const std::string trailer_angle_topic = "/em/trailer_angle";
  int trailer_angle_qos = 10;
  trailer_angle_reader_ =
      this->create_subscription<perception_msgs::msg::TrailerDetection>(
          trailer_angle_topic, trailer_angle_qos,
          std::bind(&ControlNode::GetTrailerDetectionInfo, this,
                    std::placeholders::_1));

  // const std::string pad_topic = "PadTopic";
  // int queue_length_04 = 10;
  // pad_reader_ = this->create_subscription<std_msgs::msg::String>(
  //     pad_topic, queue_length_04,
  //     std::bind(&ControlNode::GetPad, this, std::placeholders::_1));

  // Create Publisher
  const std::string control_topic = "/pnc/control";
  int control_topic_queue_length = 10;

  control_writer_ = this->create_publisher<control_msgs::msg::Control>(
      control_topic, control_topic_queue_length);
  marker_writer_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "control/predicted_trajectory_topic", 5);

  if (!control_.Init(proto_config_file_path_)) {
    AERROR << " Control::control_.Init() Failed!";
    return false;
  }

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
  local_view_.chassis_info = std::make_shared<deepway::pnc::ChassisInfo>();
  local_view_.trailer_detection = std::make_shared<deepway::pnc::TrailerDetection>();

  // --------------------for tasks debug--------------------

  control_timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
                                           std::bind(&ControlNode::Run, this));

  // Control class init
  AINFO << "ControlNode::Init() success. ";

  return true;
}

int ControlNode::Run() {
  double start_time = deepway::pnc::Time::NowInSeconds();

  control_.Proc(local_view_, &control_command_);

  // write...
  AINFO << "ControlNode nums: " << num_;
  double delta_time = deepway::pnc::Time::NowInSeconds() - start_time;
  if (delta_time > 0.005) {
    AERROR << "ControlNode time out :" << delta_time;
  }
  AINFO << "ControlNode time :" << delta_time;

  // convert control_command_ to control_msgs
  control_msgs::msg::Control msg;

  msg.acceleration = 0.5;
  msg.steering = 20;

  control_writer_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "ControlCommand has sent. ");

  ControlTrajectoriesVisualization(control_command_);

  return ++num_;
}

void ControlNode::ControlTrajectoriesVisualization(
    const deepway::control::ControlCommand& control_command) {
  visualization_msgs::msg::MarkerArray marker_array;

  // predicted trajectory
  visualization_msgs::msg::Marker predicted_marker;
  predicted_marker.header.frame_id = "map";
  predicted_marker.ns = "predicted_trajectory";
  predicted_marker.type = visualization_msgs::msg::Marker::ARROW;
  predicted_marker.action = visualization_msgs::msg::Marker::ADD;

  predicted_marker.scale.x = 0.03;
  predicted_marker.scale.y = 0.01;
  predicted_marker.scale.z = 0.01;

  predicted_marker.color.r = 0.0f;
  predicted_marker.color.g = 1.0f;
  predicted_marker.color.b = 0.0f;
  predicted_marker.color.a = 1.0;

  for (size_t i = 0;
       i <
       control_command.debug().mpc_debug().predicted_trajectory().size() - 1;
       ++i) {
    auto point = control_command.debug().mpc_debug().predicted_trajectory()[i];
    auto next_point =
        control_command.debug().mpc_debug().predicted_trajectory()[i + 1];

    predicted_marker.id = i;
    predicted_marker.pose.position.x = point.path_point().x() + 124;
    predicted_marker.pose.position.y = point.path_point().y() - 364;
    predicted_marker.pose.position.z = 0;

    geometry_msgs::msg::Point start_point;
    start_point.x = point.path_point().x() + 124;
    start_point.y = point.path_point().y() - 364;
    start_point.z = 0.0;
    predicted_marker.points.push_back(start_point);
    geometry_msgs::msg::Point end_point;
    end_point.x = next_point.path_point().x() + 124;
    end_point.y = next_point.path_point().y() - 364;
    end_point.z = 0.0;
    predicted_marker.points.push_back(end_point);

    tf2::Quaternion quaternion;
    const double yaw =
        std::atan2((next_point.path_point().y() - point.path_point().y()),
                   (next_point.path_point().x() - point.path_point().x()));
    quaternion.setRPY(0.0, 0.0, yaw);
    // AINFO << "i: " << i;
    // AINFO << "yaw: " << yaw;
    // AINFO << "predict.path_point().x(): " << point.path_point().x() + 124;
    // AINFO << "predict.path_point().y(): " << point.path_point().y() - 364;
    predicted_marker.pose.orientation.x = quaternion.x();
    predicted_marker.pose.orientation.y = quaternion.y();
    predicted_marker.pose.orientation.z = quaternion.z();
    predicted_marker.pose.orientation.w = quaternion.w();

    marker_array.markers.push_back(predicted_marker);
  }

  visualization_msgs::msg::Marker predicted_text_marker;
  predicted_text_marker.header.frame_id = "map";
  predicted_text_marker.ns = "predicted_trajectory_text";
  predicted_text_marker.type =
      visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  predicted_text_marker.action = visualization_msgs::msg::Marker::ADD;

  predicted_text_marker.scale.x = 0.01;
  predicted_text_marker.scale.y = 0.01;
  predicted_text_marker.scale.z = 0.01;

  predicted_text_marker.color.r = 0.0f;
  predicted_text_marker.color.g = 0.0f;
  predicted_text_marker.color.b = 1.0f;
  predicted_text_marker.color.a = 1.0;

  for (int i = 0;
       i <
       control_command.debug().mpc_debug().predicted_trajectory().size() - 1;
       ++i) {
    auto point = control_command.debug().mpc_debug().predicted_trajectory()[i];

    predicted_text_marker.id = i;
    predicted_text_marker.pose.position.x = point.path_point().x() + 124;
    predicted_text_marker.pose.position.y = point.path_point().y() - 364;
    predicted_text_marker.pose.position.z = 0.02;

    predicted_text_marker.pose.orientation.w = 1.0;

    predicted_text_marker.text = std::to_string(i);

    marker_array.markers.push_back(predicted_text_marker);
  }

  // resample
  visualization_msgs::msg::Marker resample_marker;

  resample_marker.header.frame_id = "map";
  resample_marker.ns = "resample_trajectory";
  resample_marker.type = visualization_msgs::msg::Marker::ARROW;
  resample_marker.action = visualization_msgs::msg::Marker::ADD;

  resample_marker.scale.x = 0.02;
  resample_marker.scale.y = 0.01;
  resample_marker.scale.z = 0.01;

  resample_marker.color.r = 1.0f;
  resample_marker.color.g = 0.0f;
  resample_marker.color.b = 0.0f;
  resample_marker.color.a = 1.0;
  size_t marker_count = 0;

  for (size_t i = 0;
       i < control_command.debug().mpc_debug().resample_trajectory().size() - 1;
       ++i) {
    auto point = control_command.debug().mpc_debug().resample_trajectory()[i];
    auto next_point =
        control_command.debug().mpc_debug().resample_trajectory()[i + 1];

    resample_marker.id = i;
    resample_marker.pose.position.x = point.path_point().x() + 124;
    resample_marker.pose.position.y = point.path_point().y() - 364;
    resample_marker.pose.position.z = 0;

    geometry_msgs::msg::Point start_point;
    start_point.x = point.path_point().x() + 124;
    start_point.y = point.path_point().y() - 364;
    start_point.z = 0.0;
    resample_marker.points.push_back(start_point);
    geometry_msgs::msg::Point end_point;
    end_point.x = next_point.path_point().x() + 124;
    end_point.y = next_point.path_point().y() - 364;
    end_point.z = 0.0;
    resample_marker.points.push_back(end_point);

    tf2::Quaternion quaternion;
    const double yaw =
        std::atan2((next_point.path_point().y() - point.path_point().y()),
                   (next_point.path_point().x() - point.path_point().x()));
    quaternion.setRPY(0.0, 0.0, yaw);
    // AINFO << "i: " << i;
    // AINFO << "yaw: " << yaw;
    // AINFO << "resample.path_point().x(): " << point.path_point().x() + 124;
    // AINFO << "resample.path_point().y(): " << point.path_point().y() - 364;
    resample_marker.pose.orientation.x = quaternion.x();
    resample_marker.pose.orientation.y = quaternion.y();
    resample_marker.pose.orientation.z = quaternion.z();
    resample_marker.pose.orientation.w = quaternion.w();

    marker_array.markers.push_back(resample_marker);
  }

  marker_writer_->publish(marker_array);
}
