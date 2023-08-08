/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/control_node.h"

#include <iomanip>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "tf2/utils.h"

void ControlNode::DeclareParameter() {
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
}

void ControlNode::LoadYamlConfig() {
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
  this->get_parameter("scenario_lane_follow_config_file",
                      scenario_lane_follow_config_file_);
  this->get_parameter("truck_config_file", truck_config_file_);
  this->get_parameter("log_dir", log_dir_);
}

void ControlNode::ResetFilePath() {
  deepway::control::FLAGS_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  deepway::pnc::FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
}

ControlNode::ControlNode(const std::string name) : Node(name) {
  DeclareParameter();
  LoadYamlConfig();
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  ResetFilePath();

  static std::shared_ptr<deepway::pnc::GlogHelper> control_log_ptr{
      new deepway::pnc::GlogHelper{"Control"}};

  ADEBUG << "[ControlNode] " << name << " Node Created!";

  Init();
  tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void ControlNode::GetTrajectory(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  ADEBUG << "[ControlNode] Trajectory message received, num: "
         << msg->header.sequence_num;

  // convert msg to trajectory of local view

  // trajectory_generator_.GenerateStraightTrajectoryConstSpeed();
  // trajectory_generator_.GenerateStraightTrajectoryAcc();

  // trajectory_generator_.GenerateStraightTrajectoryByHybridAStar();

  // trajectory_generator_.GenerateCircularMotionTrajectoryConstSpeed();
  // trajectory_generator_.GenerateCircularMotionTrajectoryAcc();

  // trajectory_generator_.GenerateSineWaveTrajectoryConstSpeed();
  // trajectory_generator_.GenerateSineWaveTrajectoryAcc();
  // trajectory_generator_.GenerateSineWaveTrajectoryAccHighSpeed();

  trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeed();
  // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeedB();
  // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryAcc();

  // trajectory_generator_.GenerateTrajectoryByFiveOrderSplines();
}

void ControlNode::GetLocalization(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  ADEBUG << "[ControlNode] Localization message received, num: "
         << msg->header.sequence_num;
  ADEBUG << "[ControlNode] Localization message received, time: "
         <<std::fixed << std::setprecision(10) << msg->header.timestamp_sec;

  // convert msg to localization of local view
  localization_.mutable_header()->set_timestamp_sec(msg->header.timestamp_sec);
  localization_.mutable_position()->set_x(
      msg->local_localize_result.position.x);
  localization_.mutable_position()->set_y(
      msg->local_localize_result.position.y);
  localization_.set_heading(msg->local_localize_result.euler_ypr.z);

  localization_.mutable_orientation()->set_qw(1);

  // localization_.mutable_linear_velocity()->set_x(
  //     msg->local_localize_result.velocity_in_vehicle.x);
  // localization_.mutable_linear_velocity()->set_y(
  //     msg->local_localize_result.velocity_in_vehicle.y);

  localization_.mutable_linear_velocity()->set_x(
      msg->local_localize_result.velocity.x);
  localization_.mutable_linear_velocity()->set_y(
      msg->local_localize_result.velocity.y);

  localization_.mutable_linear_acceleration()->set_x(
      msg->local_localize_result.linear_acceleration_in_vehicle.x);
  localization_.mutable_linear_acceleration()->set_y(
      msg->local_localize_result.linear_acceleration_in_vehicle.y);

  localization_.mutable_angular_velocity()->set_x(0);
  localization_.mutable_angular_velocity()->set_y(0);
  localization_.mutable_angular_velocity()->set_z(
      msg->local_localize_result.angular_velocity_in_vehicle.z);

  localization_.mutable_eular_angles()->set_x(0);
  localization_.mutable_eular_angles()->set_y(0);
  localization_.mutable_eular_angles()->set_z(
      msg->local_localize_result.euler_ypr.z);

  ADEBUG << "[ControlNode] localization x: " << localization_.position().x()
         << ", y: " << localization_.position().y()
         << ", heading: " << localization_.heading();
  ADEBUG << "[ControlNode] localization speed: "
         << localization_.linear_velocity().x();
}

void ControlNode::GetBrakeInfo(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] BrakeInfo message received, num: "
  //       << msg->header.sequence_num;

  // convert msg to chassis of local view, simulation not used.
}

void ControlNode::GetGearBoxInfo(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] GearBoxInfo message received, num: "
  //       << msg->header.sequence_num;

  chassis_info_.mutable_gear_info()->set_gearbox_actual(
      deepway::pnc::GearPosition::DRIVE);
  chassis_info_.mutable_gear_info()->set_gearbox_command(
      deepway::pnc::GearPosition::DRIVE);
}

void ControlNode::GetSteerInfo(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] SteerInfo message received, num: "
  //       << msg->header.sequence_num;

  chassis_info_.mutable_steer_info()->set_steer_angle_actual(
      msg->steer_angle_actual);
}

void ControlNode::GetThrottleInfo(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] ThrottleInfo message received, num: "
  //       << msg->header.sequence_num;

  // this message is not used in simulation
  chassis_info_.mutable_throttle_info()->set_motor_torque_actual(
      msg->motor_torque_actual);
}
void ControlNode::GetVehicleSpeedInfo(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] VehicleSpeedInfo message received, num: "
  //       << msg->header.sequence_num;

  chassis_info_.mutable_vehicle_speed_info()->set_speed(msg->speed);
  chassis_info_.mutable_vehicle_speed_info()->set_acceleration(
      msg->acceleration);
}
void ControlNode::GetWheelSpeedInfo(
    const chassis_msgs::msg::WheelSpeedInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] WheelSpeedInfo message received, num: "
  //       << msg->header.sequence_num;

  // not used till now.
}
void ControlNode::GetVehicleBodyInfo(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] VehicleBodyInfo message received, num: "
  //       << msg->header.sequence_num;
  chassis_info_.mutable_vehicle_body_info()->set_vehicle_mass(15400);
  chassis_info_.mutable_vehicle_body_info()->set_is_trailer_jointed(false);
}

void ControlNode::GetTrailerDetectionInfo(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg) {
  // ADEBUG << "[ControlNode] GetTrailerDetectionInfo message received, num: "
  //       << msg->header.sequence_num;
  // simulation not used
}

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
    AERROR << "[ControlNode] Init() Failed!";
    return false;
  }

  control_timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
                                           std::bind(&ControlNode::Run, this));

  // for data recorder
  // data_writer_ = std::make_unique<rosbag2_cpp::Writer>();
  // time_t raw_time;
  // char name_buffer[80];
  // std::time(&raw_time);
  // std::tm time_tm;
  // localtime_r(&raw_time, &time_tm);
  // strftime(name_buffer, 80,
  // "/deepway/src/pnc/log/rosbag2_control_%F_%H_%M_%S",
  //          &time_tm);
  // std::string ros_bag_name = name_buffer;
  // data_writer_->open(ros_bag_name);
  // data_writer_->create_topic(
  //     {"test", "control_msgs/msg/Control", rmw_get_serialization_format(),
  //     ""});

  return true;
}

void ControlNode::Run() {
  // must receive planning trajectory
  if (!localization_.has_position()) {
    AERROR << "[ControlNode] Localization info not received!";
    return;
  }
  if (!chassis_info_.has_vehicle_body_info()) {
    AERROR << "[ControlNode] vehicle body info not received!";
    return;
  }
  // steer info, gear box info
  if (!chassis_info_.has_steer_info()) {
    AERROR << "[ControlNode] steer info not received!";
    return;
  }

  // gear box info
  if (!chassis_info_.has_gear_info()) {
    AERROR << "[ControlNode] gear info not received!";
    return;
  }

  if (trajectory_generator_.Trajectory().trajectory_point().empty()) {
    ADEBUG << "[ControlNode] planning trajectory not received!";
    return;
  }

  if (fist_time_cal) {
    control_node_start_time_ = deepway::pnc::Time::NowInSeconds();
    fist_time_cal = false;
  }

  const double start_time = deepway::pnc::Time::NowInSeconds();
  data_recorder_time_ = start_time - control_node_start_time_;
  ADEBUG << "[ControlNode]  now_time: " << data_recorder_time_ << " s.";
  control_command_.mutable_debug()->set_record_time(data_recorder_time_);

  local_view_.trajectory = std::make_shared<deepway::planning::ADCTrajectory>(
      trajectory_generator_.Trajectory());

  local_view_.localization =
      std::make_shared<deepway::pnc::Localization>(localization_);

  local_view_.chassis_info =
      std::make_shared<deepway::pnc::ChassisInfo>(chassis_info_);
  local_view_.trailer_detection =
      std::make_shared<deepway::pnc::TrailerDetection>();

  // optimize blew algorithms later
  chassis_.set_steering_angle(chassis_info_.steer_info().steer_angle_actual());
  chassis_.set_gear_position(chassis_info_.gear_info().gearbox_command());
  local_view_.chassis = std::make_shared<deepway::pnc::Chassis>(chassis_);

  control_.Proc(local_view_, &control_command_);

  // convert control_command_ to control_msgs
  control_msgs::msg::Control msg;
  deepway::pnc::ControlConversion(control_command_, &msg);

  // data recorder
  // rclcpp::Time time_stamp = this->now();
  // data_writer_->write(msg, "test", time_stamp);

  control_writer_->publish(msg);
  ADEBUG << "[ControlNode] ControlCommand has sent, acc :"
         << control_command_.acceleration()
         << ", steering: " << control_command_.steering();

  // may cause whole process time out
  const double show_trajectory_time = deepway::pnc::Time::NowInMilliSeconds();
  PlanningTrajectoriesVisualization(local_view_);
  ControlTrajectoriesVisualization(control_command_);
  ADEBUG << "[ControlNode] show_trajectory_time:"
         << deepway::pnc::Time::NowInMilliSeconds() - show_trajectory_time
         << " ms.";

  const double delta_time =
      (deepway::pnc::Time::NowInSeconds() - start_time) * 1000.0;
  if (delta_time > 20.0) {
    AERROR << "[ControlNode] ControlNode time out :" << delta_time << " ms.";
  } else {
    ADEBUG << "[ControlNode] ControlNode time:" << delta_time << " ms.";
  }
  control_command_.mutable_debug()->set_cost_time(delta_time);  // pre frame
}

void ControlNode::PlanningTrajectoriesVisualization(
    const deepway::control::LocalView& local_view) {
  visualization_msgs::msg::Marker planning_marker;

  planning_marker.header.frame_id = "base_link";
  planning_marker.ns = "planning_trajectory";
  planning_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  planning_marker.action = visualization_msgs::msg::Marker::ADD;
  planning_marker.id = 0;

  planning_marker.scale.x = 0.05;
  planning_marker.scale.y = 0.05;
  planning_marker.scale.z = 0.05;

  planning_marker.color.r = 0.0f;
  planning_marker.color.g = 0.0f;
  planning_marker.color.b = 1.0f;
  planning_marker.color.a = 1.0;

  const int32_t index = control_.Injector()->matched_point_index();
  const int32_t start_index = (index - 40) < 0 ? 0 : (index - 40);
  const int32_t end_index =
      (index + 40) < local_view.trajectory->trajectory_point().size() - 1
          ? (index + 40)
          : local_view.trajectory->trajectory_point().size() - 1;

  for (size_t i = start_index; i < end_index; ++i) {
    geometry_msgs::msg::Point start_point;
    start_point.x =
        local_view.trajectory->trajectory_point()[i].path_point().x();
    start_point.y =
        local_view.trajectory->trajectory_point()[i].path_point().y();
    planning_marker.points.push_back(start_point);
  }

  marker_array_.markers.push_back(planning_marker);
}

void ControlNode::ControlTrajectoriesVisualization(
    const deepway::control::ControlCommand& control_command) {
  if (control_command.debug().mpc_debug().predicted_trajectory().empty() ||
      control_command.debug().mpc_debug().resample_trajectory().empty()) {
    AERROR << "[ControlNode] ControlTrajectoriesVisualization Failed! ";
    return;
  }
  // 1. predicted trajectory
  visualization_msgs::msg::Marker predicted_marker;
  predicted_marker.header.frame_id = "base_link";
  predicted_marker.ns = "predicted_trajectory";
  predicted_marker.type = visualization_msgs::msg::Marker::SPHERE;
  predicted_marker.action = visualization_msgs::msg::Marker::ADD;

  predicted_marker.scale.x = 0.1;
  predicted_marker.scale.y = 0.1;
  predicted_marker.scale.z = 0.1;

  predicted_marker.color.r = 0.0f;
  predicted_marker.color.g = 1.0f;
  predicted_marker.color.b = 0.0f;
  predicted_marker.color.a = 1.0;

  predicted_marker.pose.orientation.x = 0.0;
  predicted_marker.pose.orientation.y = 0.0;
  predicted_marker.pose.orientation.z = 0.0;
  predicted_marker.pose.orientation.w = 1.0;

  for (size_t i = 0;
       i < control_command.debug().mpc_debug().predicted_trajectory().size();
       ++i) {
    auto point = control_command.debug().mpc_debug().predicted_trajectory()[i];

    predicted_marker.id = i;
    predicted_marker.pose.position.x = point.path_point().x();
    predicted_marker.pose.position.y = point.path_point().y();
    predicted_marker.pose.position.z = 0;

    marker_array_.markers.push_back(predicted_marker);
  }

  // visualization_msgs::msg::Marker predicted_text_marker;
  // predicted_text_marker.header.frame_id = "base_link";
  // predicted_text_marker.ns = "predicted_trajectory_text";
  // predicted_text_marker.type =
  //     visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  // predicted_text_marker.action = visualization_msgs::msg::Marker::ADD;

  // predicted_text_marker.scale.x = 0.1;
  // predicted_text_marker.scale.y = 0.1;
  // predicted_text_marker.scale.z = 0.1;

  // predicted_text_marker.color.r = 0.0f;
  // predicted_text_marker.color.g = 0.0f;
  // predicted_text_marker.color.b = 1.0f;
  // predicted_text_marker.color.a = 1.0;

  // for (int i = 0;
  //      i <
  //      control_command.debug().mpc_debug().predicted_trajectory().size() - 1;
  //      ++i) {
  //   auto point =
  //   control_command.debug().mpc_debug().predicted_trajectory()[i];

  //   predicted_text_marker.id = i;
  //   predicted_text_marker.pose.position.x = point.path_point().x();
  //   predicted_text_marker.pose.position.y = point.path_point().y();
  //   predicted_text_marker.pose.position.z = 0.02;

  //   predicted_text_marker.pose.orientation.w = 1.0;

  //   predicted_text_marker.text = std::to_string(i);

  //   marker_array_.markers.push_back(predicted_text_marker);
  // }

  // 2. resample trajectory
  visualization_msgs::msg::Marker resample_marker;

  resample_marker.header.frame_id = "base_link";
  resample_marker.ns = "resample_trajectory";
  resample_marker.type = visualization_msgs::msg::Marker::ARROW;
  resample_marker.action = visualization_msgs::msg::Marker::ADD;

  resample_marker.scale.x = 0.2;
  resample_marker.scale.y = 0.1;
  resample_marker.scale.z = 0.1;

  resample_marker.color.r = 1.0f;
  resample_marker.color.g = 0.0f;
  resample_marker.color.b = 0.0f;
  resample_marker.color.a = 1.0;

  for (size_t i = 0;
       i < control_command.debug().mpc_debug().resample_trajectory().size() - 1;
       ++i) {
    auto point = control_command.debug().mpc_debug().resample_trajectory()[i];
    auto next_point =
        control_command.debug().mpc_debug().resample_trajectory()[i + 1];

    resample_marker.id = i;
    resample_marker.pose.position.x = point.path_point().x();
    resample_marker.pose.position.y = point.path_point().y();
    resample_marker.pose.position.z = 0;

    geometry_msgs::msg::Point start_point;
    start_point.x = point.path_point().x();
    start_point.y = point.path_point().y();
    start_point.z = 0.0;
    resample_marker.points.push_back(start_point);
    geometry_msgs::msg::Point end_point;
    end_point.x = next_point.path_point().x();
    end_point.y = next_point.path_point().y();
    end_point.z = 0.0;
    resample_marker.points.push_back(end_point);

    tf2::Quaternion quaternion;
    const double yaw =
        std::atan2((next_point.path_point().y() - point.path_point().y()),
                   (next_point.path_point().x() - point.path_point().x()));
    quaternion.setRPY(0.0, 0.0, yaw);

    resample_marker.pose.orientation.x = quaternion.x();
    resample_marker.pose.orientation.y = quaternion.y();
    resample_marker.pose.orientation.z = quaternion.z();
    resample_marker.pose.orientation.w = quaternion.w();

    marker_array_.markers.push_back(resample_marker);
  }

  // clear old marker
  visualization_msgs::msg::MarkerArray temp_marker_array;
  visualization_msgs::msg::Marker delete_marker;
  delete_marker.action = 3;
  temp_marker_array.markers.push_back(delete_marker);
  marker_writer_->publish(temp_marker_array);

  marker_writer_->publish(marker_array_);
  marker_array_.markers.clear();
}
