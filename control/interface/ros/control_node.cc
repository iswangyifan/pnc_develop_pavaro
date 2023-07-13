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
  AINFO << "[ControlNode] " << name << " Node Created!";

  Init();
  tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void ControlNode::GetTrajectory(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  AINFO << "[ControlNode] Trajectory message received, num: "
        << msg->header.sequence_num;

  // convert msg to trajectory of local view

  double start_x = 0;
  double start_y = 0;
  double start_heading = 0;

  const double count = 500;
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());  // ??
  trajectory_.mutable_estop()->set_is_estop(false);
  trajectory_.set_total_path_length(100);
  trajectory_.set_total_path_time(count * 0.01);

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;
  const double acc = 1.0;

  for (size_t i = 0; i < count; i++) {
    point.set_relative_time(i * 0.01);

    if (i <= 200) {
      point.set_v(acc * i * 0.01);
      point.set_a(acc);
    } else {
      point.set_v(2.0);
      point.set_a(0.0);
    }

    point.mutable_path_point()->set_x(
        start_x + 0.5 * point.a() * i * i * 0.01 * 0.01 + point.v() * i * 0.01);
    point.mutable_path_point()->set_y(start_y);
    point.mutable_path_point()->set_theta(start_heading);
    point.mutable_path_point()->set_kappa(0.001);
    point.mutable_path_point()->set_s(point.path_point().x() - start_x);
    if (i < 50 || i > 450 ) {
      ADEBUG << "[ControlNode] trajectory_point: " <<
      point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  // trajectory_.set_trajectory_type(deepway::planning::ADCTrajectory::TrajectoryType::NORMAL);
  trajectory_.set_direction(deepway::pnc::Direction::FORWARD);
}

void ControlNode::GetLocalization(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  AINFO << "[ControlNode] Localization message received, num: "
        << msg->header.sequence_num;

  // convert msg to localization of local view
  localization_.mutable_header()->set_timestamp_sec(msg->header.timestamp_sec);
  localization_.mutable_position()->set_x(
      msg->local_localize_result.position.x);
  localization_.mutable_position()->set_y(
      msg->local_localize_result.position.y);
  localization_.set_heading(msg->local_localize_result.euler_ypr.z);

  localization_.mutable_orientation()->set_qw(1);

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

  // localization_.mutable_position()->set_x(1.0);
  // localization_.mutable_position()->set_y(1.0);
  // localization_.set_heading(0.0);

  AINFO << "[ControlNode] x: " << localization_.position().x()
        << ", y: " << localization_.position().y()
        << ", z: " << localization_.heading();
}

void ControlNode::GetBrakeInfo(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  AINFO << "[ControlNode] BrakeInfo message received, num: "
        << msg->header.sequence_num;

  // convert msg to chassis of local view, simulation not used.
}

void ControlNode::GetGearBoxInfo(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
  AINFO << "[ControlNode] GearBoxInfo message received, num: "
        << msg->header.sequence_num;

  chassis_info_.mutable_gear_info()->set_gearbox_actual(
      deepway::pnc::GearPosition::DRIVE);
  chassis_info_.mutable_gear_info()->set_gearbox_command(
      deepway::pnc::GearPosition::DRIVE);
}

void ControlNode::GetSteerInfo(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg) {
  AINFO << "[ControlNode] SteerInfo message received, num: "
        << msg->header.sequence_num;

  chassis_info_.mutable_steer_info()->set_steer_angle_actual(
      msg->steer_angle_actual);
}

void ControlNode::GetThrottleInfo(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
  AINFO << "[ControlNode] ThrottleInfo message received, num: "
        << msg->header.sequence_num;

  // this message is not used in simulation
  chassis_info_.mutable_throttle_info()->set_motor_torque_actual(
      msg->motor_torque_actual);
}
void ControlNode::GetVehicleSpeedInfo(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
  AINFO << "[ControlNode] VehicleSpeedInfo message received, num: "
        << msg->header.sequence_num;

  chassis_info_.mutable_vehicle_speed_info()->set_speed(msg->speed);
  chassis_info_.mutable_vehicle_speed_info()->set_acceleration(
      msg->acceleration);
}
void ControlNode::GetWheelSpeedInfo(
    const chassis_msgs::msg::WheelSpeedInfo::SharedPtr msg) {
  AINFO << "[ControlNode] WheelSpeedInfo message received, num: "
        << msg->header.sequence_num;

  // not used till now.
}
void ControlNode::GetVehicleBodyInfo(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  AINFO << "[ControlNode] VehicleBodyInfo message received, num: "
        << msg->header.sequence_num;
  chassis_info_.mutable_vehicle_body_info()->set_vehicle_mass(15400);
  chassis_info_.mutable_vehicle_body_info()->set_is_trailer_jointed(false);
}

void ControlNode::GetTrailerDetectionInfo(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg) {
  AINFO << "[ControlNode] GetTrailerDetectionInfo message received, num: "
        << msg->header.sequence_num;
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

  // Control class init
  AINFO << "[ControlNode] Init() success. ";

  return true;
}

int ControlNode::Run() {
  double start_time = deepway::pnc::Time::NowInSeconds();

  // must receive planning trajectory
  if (!localization_.has_position()) {
    AERROR << "[ControlNode] Localization info not received!";
    AINFO << "[ControlNode] ControlNode nums: " << num_;
    return ++num_;
  }
  if (!chassis_info_.has_vehicle_body_info()) {
    AERROR << "[ControlNode] vehicle body info not received!";
    AINFO << "[ControlNode] ControlNode nums: " << num_;
    return ++num_;
  }
  // steer info, gear box info
  if (!chassis_info_.has_steer_info()) {
    AERROR << "[ControlNode] steer info not received!";
    AINFO << "[ControlNode] ControlNode nums: " << num_;
    return ++num_;
  }

  // gear box info
  if (!chassis_info_.has_gear_info()) {
    AERROR << "[ControlNode] gear info not received!";
    AINFO << "[ControlNode] ControlNode nums: " << num_;
    return ++num_;
  }

  if (trajectory_.trajectory_point().empty()) {
    AERROR << "[ControlNode] planning trajectory not received!";
    AINFO << "[ControlNode] ControlNode nums: " << num_;
    return ++num_;
  }

  local_view_.trajectory =
      std::make_shared<deepway::planning::ADCTrajectory>(trajectory_);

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

  // write...
  AINFO << "[ControlNode] ControlNode nums: " << num_;
  double delta_time = deepway::pnc::Time::NowInSeconds() - start_time;
  if (delta_time > 0.005) {
    AERROR << "[ControlNode] ControlNode time out :" << delta_time;
  }
  AINFO << "[ControlNode] ControlNode time :" << delta_time;

  // convert control_command_ to control_msgs
  control_msgs::msg::Control msg;

  msg.acceleration = control_command_.acceleration();
  msg.steering = control_command_.steering();

  control_writer_->publish(msg);
  AINFO << "[ControlNode] ControlCommand has sent, acc :"
        << control_command_.acceleration()
        << ", steering: " << control_command_.steering();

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

  if (control_command.debug().mpc_debug().predicted_trajectory().empty() ||
      control_command.debug().mpc_debug().resample_trajectory().empty()) {
    AERROR << "[ControlNode] ControlTrajectoriesVisualization Failed! ";
    return;
  }
  for (size_t i = 0;
       i <
       control_command.debug().mpc_debug().predicted_trajectory().size() - 1;
       ++i) {
    auto point = control_command.debug().mpc_debug().predicted_trajectory()[i];
    auto next_point =
        control_command.debug().mpc_debug().predicted_trajectory()[i + 1];

    predicted_marker.id = i;
    predicted_marker.pose.position.x = point.path_point().x();
    predicted_marker.pose.position.y = point.path_point().y();
    predicted_marker.pose.position.z = 0;

    geometry_msgs::msg::Point start_point;
    start_point.x = point.path_point().x();
    start_point.y = point.path_point().y();
    start_point.z = 0.0;
    predicted_marker.points.push_back(start_point);
    geometry_msgs::msg::Point end_point;
    end_point.x = next_point.path_point().x();
    end_point.y = next_point.path_point().y();
    end_point.z = 0.0;
    predicted_marker.points.push_back(end_point);

    tf2::Quaternion quaternion;
    const double yaw =
        std::atan2((next_point.path_point().y() - point.path_point().y()),
                   (next_point.path_point().x() - point.path_point().x()));
    quaternion.setRPY(0.0, 0.0, yaw);
    // AINFO << "[ControlNode] i: " << i;
    // AINFO << "[ControlNode] yaw: " << yaw;
    // AINFO << "[ControlNode] predict.path_point().x(): " <<
    // point.path_point().x() + 124; AINFO << "[ControlNode]
    // predict.path_point().y(): " << point.path_point().y() - 364;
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
    predicted_text_marker.pose.position.x = point.path_point().x();
    predicted_text_marker.pose.position.y = point.path_point().y();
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
    // AINFO << "[ControlNode] i: " << i;
    // AINFO << "[ControlNode] yaw: " << yaw;
    // AINFO << "[ControlNode] resample.path_point().x(): " <<
    // point.path_point().x() + 124; AINFO << "[ControlNode]
    // resample.path_point().y(): " << point.path_point().y() - 364;
    resample_marker.pose.orientation.x = quaternion.x();
    resample_marker.pose.orientation.y = quaternion.y();
    resample_marker.pose.orientation.z = quaternion.z();
    resample_marker.pose.orientation.w = quaternion.w();

    marker_array.markers.push_back(resample_marker);
  }

  marker_writer_->publish(marker_array);
}
