/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/ros/control_node.h"

#include <iomanip>

#include "common/control_gflags.h"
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
  deepway::control::FLAGS_control_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
  this->get_parameter("use_sim_time", FLAGS_use_sim_time);
}

ControlNode::ControlNode(const rclcpp::NodeOptions& options)
    : Node("control", options) {
  DeclareParameter();
  LoadYamlConfig();

  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  deepway::pnc::File::LogGflagConfig(gflag_config_file_path_);
  ResetFilePath();

  // static std::shared_ptr<deepway::pnc::GlogHelper> control_log_ptr{
  //     new deepway::pnc::GlogHelper{"Control"}};

  ADEBUG << "control Node Created!";

  // add time for logger
  // ADEBUG << std::fixed << "logger start time: "
  //        << deepway::pnc::Time::NowInDateWithSec(
  //               deepway::pnc::Time::NowInSeconds());

  Init();
}

void ControlNode::GetTrajectory(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  ADEBUG << "Trajectory message received, num: "
         << msg->common_header.sequence_num
         << ", path total time: " << msg->total_path_time << " s, "
         << ", is replan: " << msg->is_replan
         << ", trajectory type: " << (int)(msg->trajectory_type);
  // ADEBUG << "Trajectory message received, sent time: "
  //        << std::fixed << std::setprecision(10) <<
  //        msg->common_header.timestamp_sec;
  // ADEBUG << " receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  // ADEBUG << "GetTrajectory thread: "
  //        << std::this_thread::get_id();
  // ADEBUG << "total path length: " << msg->total_path_length;

  // convert msg to trajectory of local view
  if (!deepway::control::FLAGS_enable_control_test) {
    deepway::pnc::PlanningConversion(msg, trajectory_ptr_.get());
  } else {
    ADEBUG << "get trajectory from trajectory_generator.";
    trajectory_generator_.SetHeaderTime(deepway::pnc::Time::NowInSeconds());
    local_view_.trajectory = std::make_shared<deepway::planning::ADCTrajectory>(
        trajectory_generator_.Trajectory());
  }
  // for (int i = 0; i < trajectory_ptr_->trajectory_point().size(); ++i) {
  //   ADEBUG << "trajectory point i: " << i << ", "
  //          << trajectory_ptr_->trajectory_point()[i].ShortDebugString();
  // }
}

void ControlNode::GetLocalization(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  // ADEBUG << "Localization message received, sent time: " << std::fixed
  //        << std::setprecision(10) << msg->common_header.timestamp_sec;
  // ADEBUG << " receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  // ADEBUG << "Localization message received, num: "
  //        << msg->common_header.sequence_num;

  // convert msg to localization of local view
  LocalizationConversion(msg, localization_.get());
  // ADEBUG << "localization x: " << localization_->position().x()
  //        << ", y: " << localization_->position().y()
  //        << ", heading: " << localization_->eular_angles().x();
  // ADEBUG << "localization speed: " << localization_->linear_velocity().x();
  // ADEBUG << "GetLocalization thread: "
  //        << std::this_thread::get_id();
}

void ControlNode::GetChassisInfo(
    const chassis_msgs::msg::ChassisInfo::SharedPtr msg) {
  // ADEBUG << "ChassisInfo message received, num: "
  //        << msg->common_header.sequence_num;
  // ADEBUG << " receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";

  // convert msg to chassis of local view
  BrakeInfoConversion(msg, chassis_info_->mutable_brake_info());
  GearBoxInfoConversion(msg, chassis_info_->mutable_gear_info());
  SteerInfoConversion(msg, chassis_info_->mutable_steer_info());
  ThrottleInfoConversion(msg, chassis_info_->mutable_throttle_info());
  VehicleSpeedInfoConversion(msg, chassis_info_->mutable_vehicle_speed_info());
}

void ControlNode::GetVehicleBodyInfo(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  // ADEBUG << "VehicleBodyInfo message received, num: "
  //        << msg->common_header.sequence_num;
  // ADEBUG << " receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  VehicleBodyInfoConversion(msg, chassis_info_->mutable_vehicle_body_info());
  HNPStatusConversion(msg, local_view_.hnp_status.get());

  // ADEBUG << "GetVehicleBodyInfo thread: "
  //        << std::this_thread::get_id();
}


// void ControlNode::GetTrailerDetectionInfo(
//     const perception_em_msgs::msg::TrailerDetection::SharedPtr msg) {
//   // ADEBUG << "GetTrailerDetectionInfo message received, num: "
//   //        << msg->common_header.sequence_num;
//   // ADEBUG << " receive time : " << std::fixed
//   //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
//   //        << " s.";
//   // ADEBUG << "GetTrailerDetectionInfo thread: "
//   //        << std::this_thread::get_id();
// }

void ControlNode::CreateReaders() {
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

  const std::string chassis_topic = "/data_interface/chassis/chassis_info";
  int chassis_qos = 10;
  chassis_reader_ = this->create_subscription<chassis_msgs::msg::ChassisInfo>(
      chassis_topic, chassis_qos,
      std::bind(&ControlNode::GetChassisInfo, this, std::placeholders::_1));

  const std::string vehicle_body_topic = "/data_interface/chassis/vehicle_body";
  int vehicle_body_qos = 10;
  vehicle_body_reader_ =
      this->create_subscription<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, vehicle_body_qos,
          std::bind(&ControlNode::GetVehicleBodyInfo, this,
                    std::placeholders::_1));

  // const std::string trailer_angle_topic =
  // "/perception/em/inner/lidar_trailer_detection"; int trailer_angle_qos = 10;
  // trailer_angle_reader_ =
  //     this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
  //         trailer_angle_topic, trailer_angle_qos,
  //         std::bind(&ControlNode::GetTrailerDetectionInfo, this,
  //                   std::placeholders::_1));
}

bool ControlNode::Init() {
  // init local view
  local_view_.trailer_detection =
      std::make_shared<deepway::pnc::TrailerDetection>();

  trajectory_ptr_ = std::make_shared<deepway::planning::ADCTrajectory>();
  local_view_.trajectory = trajectory_ptr_;

  localization_ = std::make_shared<deepway::pnc::Localization>();
  local_view_.localization = localization_;

  chassis_info_ = std::make_shared<deepway::pnc::ChassisInfo>();
  local_view_.chassis_info = chassis_info_;

  local_view_.hnp_status = std::make_shared<deepway::pnc::HNPStatus>();

  // Create Subscriptions
  CreateReaders();

  // Create Publisher
  const std::string control_topic = "/pnc/control";
  int control_topic_queue_length = 10;
  control_writer_ = this->create_publisher<control_msgs::msg::Control>(
      control_topic, control_topic_queue_length);
  marker_writer_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/pnc/control/predicted_trajectory_topic", 10);

  if (!control_.Init(proto_config_file_path_)) {
    AERROR << "Init() Failed!";
    return false;
  }

  if (deepway::control::FLAGS_enable_control_test) {
    ADEBUG << "control test mode ...";
    // 1. straight line, const speed
    // trajectory_generator_.GenerateStraightTrajectoryConstSpeed();

    // 2. circular line, need set init wheel_angle in dynamic_model
    trajectory_generator_.GenerateCircularMotionTrajectoryConstSpeed();
    // trajectory_generator_.GenerateCircularMotionTrajectoryAcc();

    // 3. generate trajectory by hybrid a star
    // trajectory_generator_.GenerateStraightTrajectoryByHybridAStar();

    // trajectory_generator_.GenerateStraightTrajectoryAcc();

    // 4. sine wave
    // trajectory_generator_.GenerateSineWaveTrajectoryConstSpeed();
    // trajectory_generator_.GenerateSineWaveTrajectoryAcc();

    // 5. double lane change
    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeed();
    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeedB();
    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryAcc();

    // trajectory_generator_.GenerateTrajectoryByFiveOrderSplines();
  }

  int cycle_time =
      static_cast<int>(deepway::control::FLAGS_control_period * 1000.0);
  control_timer_ = rclcpp::create_timer(this, this->get_clock(),
                                        std::chrono::milliseconds(cycle_time),
                                        std::bind(&ControlNode::Run, this));

  return true;
}

void ControlNode::Run() {
  ADEBUG << "<========================Run Start========================>";
  const double start_time = deepway::pnc::Time::NowInSeconds();

  if (fist_time_cal_) {
    control_node_start_time_ = start_time;
    pre_data_recorder_time_ = start_time - 0.02;
    fist_time_cal_ = false;
  }

  data_recorder_time_ = start_time - control_node_start_time_;
  ADEBUG << "now_time relative: " << data_recorder_time_ << " s"
         << ", now_time absolute : "
         << deepway::pnc::Time::NowInDateWithSec(start_time) << " s.";
  deepway::control::ControlCommand control_command;
  control_command.mutable_debug()->set_relative_record_time(
      data_recorder_time_);
  const double control_cycle_time = start_time - pre_data_recorder_time_;
  if (control_cycle_time > 0.025) {
    AWARN << "control_cycle time out: " << control_cycle_time * 1000.0
          << " ms.";
  }
  control_command.mutable_debug()->set_control_cycle_time(control_cycle_time *
                                                          1000.0);
  control_command.mutable_debug()->set_control_node_cost_time(
      control_node_cost_time_);
  pre_data_recorder_time_ = start_time;

  control_.Proc(local_view_, &control_command);

  control_msgs::msg::Control msg;
  deepway::pnc::ControlConversion(control_command, &msg);
  control_writer_->publish(std::move(msg));
  ADEBUG << "ControlCommand has sent, wheel_torque :"
         << control_command.wheel_torque()
         << ", steering: " << control_command.steering()
         << ", decelerate: " << control_command.decelerate()
         << ", sequence_number: " << control_command.header().sequence_num();

  // sent predicted trajectories
  if (local_view_.hnp_status->status() ==
          deepway::pnc::HNPStatus::HNP_CONTROL ||
      local_view_.hnp_status->status() == deepway::pnc::HNPStatus::HNP_MRM_1) {
    const double show_trajectory_time = deepway::pnc::Time::NowInMilliSeconds();
    if (deepway::control::FLAGS_enable_control_test) {
      PlanningTrajectoriesVisualization(local_view_);
    }
    ControlTrajectoriesVisualization(control_command);
    ADEBUG << "show_trajectory_time:"
           << deepway::pnc::Time::NowInMilliSeconds() - show_trajectory_time
           << " ms.";
  } else {
    // clear old marker
    visualization_msgs::msg::MarkerArray temp_marker_array;
    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = 3;
    temp_marker_array.markers.push_back(delete_marker);
    marker_writer_->publish(temp_marker_array);
  }

  control_node_cost_time_ =
      (deepway::pnc::Time::NowInSeconds() - start_time) * 1000.0;
  if (control_node_cost_time_ > 15.0) {
    AWARN << "ControlNode time out :" << control_node_cost_time_ << " ms.";
  }
  ADEBUG << "cost time: " << control_node_cost_time_ << "\n";
}

void ControlNode::ControlTrajectoriesVisualization(
    const deepway::control::ControlCommand& control_command) {
  // clear old marker
  auto pnc_loc = deepway::pnc::TruckStateProvider::localize_pose();
  visualization_msgs::msg::MarkerArray temp_marker_array;
  visualization_msgs::msg::Marker delete_marker;
  delete_marker.action = 3;
  temp_marker_array.markers.push_back(delete_marker);
  marker_writer_->publish(temp_marker_array);

  // matched position point
  if (control_command.debug().mpc_sl_debug().has_matched_position_point()) {
    visualization_msgs::msg::Marker matched_point_marker;

    matched_point_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      matched_point_marker.header.frame_id = "local";
    }
    matched_point_marker.ns = "matched_position_point_marker";
    matched_point_marker.type = visualization_msgs::msg::Marker::POINTS;
    matched_point_marker.action = visualization_msgs::msg::Marker::ADD;
    matched_point_marker.id = 0;

    matched_point_marker.scale.x = 0.2;
    matched_point_marker.scale.y = 0.2;
    matched_point_marker.scale.z = 0.2;

    matched_point_marker.color.r = 0.0f;
    matched_point_marker.color.g = 1.0f;
    matched_point_marker.color.b = 0.0f;
    matched_point_marker.color.a = 1.0;

    geometry_msgs::msg::Point matched_position_point;
    matched_position_point.x = control_command.debug()
                                   .mpc_sl_debug()
                                   .matched_position_point()
                                   .path_point()
                                   .x() - pnc_loc.x;
    matched_position_point.y = control_command.debug()
                                   .mpc_sl_debug()
                                   .matched_position_point()
                                   .path_point()
                                   .y() - pnc_loc.y;

    matched_point_marker.points.push_back(matched_position_point);
    marker_array_.markers.push_back(matched_point_marker);
  }

  if (control_command.debug().mpc_sl_debug().has_matched_point()) {
    visualization_msgs::msg::Marker matched_marker;

    matched_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      matched_marker.header.frame_id = "local";
    }
    matched_marker.ns = "matched_point_marker";
    matched_marker.type = visualization_msgs::msg::Marker::POINTS;
    matched_marker.action = visualization_msgs::msg::Marker::ADD;
    matched_marker.id = 0;

    matched_marker.scale.x = 0.2;
    matched_marker.scale.y = 0.2;
    matched_marker.scale.z = 0.2;

    matched_marker.color.r = 0.0f;
    matched_marker.color.g = 1.0f;
    matched_marker.color.b = 1.0f;
    matched_marker.color.a = 1.0;

    geometry_msgs::msg::Point matched_point;
    matched_point.x =
        control_command.debug().mpc_sl_debug().matched_point().path_point().x() - pnc_loc.x;
    matched_point.y =
        control_command.debug().mpc_sl_debug().matched_point().path_point().y() - pnc_loc.y;

    matched_marker.points.push_back(matched_point);
    marker_array_.markers.push_back(matched_marker);
  }

  if (!control_command.debug().mpc_debug().resample_trajectory().empty()) {
    ADEBUG << "show mpc task trajectory";
    visualization_msgs::msg::Marker predicted_marker;
    predicted_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      predicted_marker.header.frame_id = "local";
    }
    predicted_marker.ns = "predicted_trajectory";
    predicted_marker.type = visualization_msgs::msg::Marker::SPHERE;
    predicted_marker.action = visualization_msgs::msg::Marker::ADD;

    predicted_marker.scale.x = 0.1;
    predicted_marker.scale.y = 0.1;
    predicted_marker.scale.z = 0.1;

    predicted_marker.color.r = 0.0f;
    predicted_marker.color.g = 0.0f;
    predicted_marker.color.b = 1.0f;
    predicted_marker.color.a = 1.0;

    predicted_marker.pose.orientation.x = 0.0;
    predicted_marker.pose.orientation.y = 0.0;
    predicted_marker.pose.orientation.z = 0.0;
    predicted_marker.pose.orientation.w = 1.0;

    for (int i = 0;
         i < control_command.debug().mpc_debug().predicted_trajectory().size();
         ++i) {
      predicted_marker.id = i;
      predicted_marker.pose.position.x = control_command.debug()
                                             .mpc_debug()
                                             .predicted_trajectory()[i]
                                             .path_point()
                                             .x() - pnc_loc.x;
      predicted_marker.pose.position.y = control_command.debug()
                                             .mpc_debug()
                                             .predicted_trajectory()[i]
                                             .path_point()
                                             .y() - pnc_loc.y;
      predicted_marker.pose.position.z = 0;

      marker_array_.markers.push_back(predicted_marker);
    }

    visualization_msgs::msg::Marker resample_marker;

    resample_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      resample_marker.header.frame_id = "local";
    }
    resample_marker.ns = "resample_trajectory";
    resample_marker.type = visualization_msgs::msg::Marker::SPHERE;
    resample_marker.action = visualization_msgs::msg::Marker::ADD;

    resample_marker.scale.x = 0.1;
    resample_marker.scale.y = 0.1;
    resample_marker.scale.z = 0.1;

    resample_marker.color.r = 1.0f;
    resample_marker.color.g = 0.0f;
    resample_marker.color.b = 0.0f;
    resample_marker.color.a = 1.0;

    resample_marker.pose.orientation.x = 0.0;
    resample_marker.pose.orientation.y = 0.0;
    resample_marker.pose.orientation.z = 0.0;
    resample_marker.pose.orientation.w = 1.0;

    for (int i = 0;
         i < control_command.debug().mpc_debug().resample_trajectory().size();
         ++i) {
      resample_marker.id = i;
      resample_marker.pose.position.x = control_command.debug()
                                            .mpc_debug()
                                            .resample_trajectory()[i]
                                            .path_point()
                                            .x() - pnc_loc.x;
      resample_marker.pose.position.y = control_command.debug()
                                            .mpc_debug()
                                            .resample_trajectory()[i]
                                            .path_point()
                                            .y() - pnc_loc.y;
      resample_marker.pose.position.z = 0;

      marker_array_.markers.push_back(resample_marker);
    }

    marker_writer_->publish(marker_array_);
    marker_array_.markers.clear();
    return;
  }

  if (!control_command.debug().mpc_sl_debug().resample_trajectory().empty()) {
    ADEBUG << "show mpc sl task trajectory";
    visualization_msgs::msg::Marker predicted_marker;
    predicted_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      predicted_marker.header.frame_id = "local";
    }
    predicted_marker.ns = "predicted_trajectory";
    predicted_marker.type = visualization_msgs::msg::Marker::SPHERE;
    predicted_marker.action = visualization_msgs::msg::Marker::ADD;

    predicted_marker.scale.x = 0.1;
    predicted_marker.scale.y = 0.1;
    predicted_marker.scale.z = 0.1;

    predicted_marker.color.r = 0.0f;
    predicted_marker.color.g = 0.0f;
    predicted_marker.color.b = 1.0f;
    predicted_marker.color.a = 1.0;

    predicted_marker.pose.orientation.x = 0.0;
    predicted_marker.pose.orientation.y = 0.0;
    predicted_marker.pose.orientation.z = 0.0;
    predicted_marker.pose.orientation.w = 1.0;

    for (int i = 0;
         i <
         control_command.debug().mpc_sl_debug().predicted_trajectory().size();
         ++i) {
      predicted_marker.id = i;
      predicted_marker.pose.position.x = control_command.debug()
                                             .mpc_sl_debug()
                                             .predicted_trajectory()[i]
                                             .path_point()
                                             .x() - pnc_loc.x;
      predicted_marker.pose.position.y = control_command.debug()
                                             .mpc_sl_debug()
                                             .predicted_trajectory()[i]
                                             .path_point()
                                             .y() - pnc_loc.y;
      predicted_marker.pose.position.z = 0;

      marker_array_.markers.push_back(predicted_marker);
    }

    // resample trajectory
    visualization_msgs::msg::Marker resample_marker;

    resample_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      resample_marker.header.frame_id = "local";
    }
    resample_marker.ns = "resample_trajectory";
    resample_marker.type = visualization_msgs::msg::Marker::SPHERE;
    resample_marker.action = visualization_msgs::msg::Marker::ADD;

    resample_marker.scale.x = 0.1;
    resample_marker.scale.y = 0.1;
    resample_marker.scale.z = 0.1;

    resample_marker.color.r = 1.0f;
    resample_marker.color.g = 0.0f;
    resample_marker.color.b = 0.0f;
    resample_marker.color.a = 1.0;

    resample_marker.pose.orientation.x = 0.0;
    resample_marker.pose.orientation.y = 0.0;
    resample_marker.pose.orientation.z = 0.0;
    resample_marker.pose.orientation.w = 1.0;

    for (int i = 0;
         i <
         control_command.debug().mpc_sl_debug().resample_trajectory().size();
         ++i) {
      resample_marker.id = i;
      resample_marker.pose.position.x = control_command.debug()
                                            .mpc_sl_debug()
                                            .resample_trajectory()[i]
                                            .path_point()
                                            .x() - pnc_loc.x;
      resample_marker.pose.position.y = control_command.debug()
                                            .mpc_sl_debug()
                                            .resample_trajectory()[i]
                                            .path_point()
                                            .y() - pnc_loc.y;
      resample_marker.pose.position.z = 0;

      marker_array_.markers.push_back(resample_marker);
    }

    marker_writer_->publish(marker_array_);
    marker_array_.markers.clear();
    return;
  }

  ADEBUG << "no trajectories can be showed! ";
}

void ControlNode::PlanningTrajectoriesVisualization(
    const deepway::control::LocalView& local_view) {
  visualization_msgs::msg::Marker planning_marker;
  auto pnc_loc = deepway::pnc::TruckStateProvider::localize_pose();
  if (local_view.trajectory->trajectory_point().empty()) {
    return;
  }

  planning_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    planning_marker.header.frame_id = "local";
  }
  planning_marker.ns = "planning_trajectory";
  planning_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  planning_marker.action = visualization_msgs::msg::Marker::ADD;
  planning_marker.id = 0;

  planning_marker.scale.x = 0.1;
  planning_marker.scale.y = 0.1;
  planning_marker.scale.z = 0.1;

  planning_marker.color.r = 0.0f;
  planning_marker.color.g = 1.0f;
  planning_marker.color.b = 0.0f;
  planning_marker.color.a = 1.0;

  const size_t index = control_.Injector()->matched_point_index();
  const size_t start_index = (index - 100) < 0 ? 0 : (index - 100);
  const size_t end_index =
      (index + 100) < local_view.trajectory->trajectory_point().size() - 1
          ? (index + 100)
          : local_view.trajectory->trajectory_point().size() - 1;

  for (size_t i = start_index; i < end_index; ++i) {
    geometry_msgs::msg::Point start_point;
    start_point.x =
        local_view.trajectory->trajectory_point()[static_cast<int>(i)]
            .path_point()
            .x() - pnc_loc.x;
    start_point.y =
        local_view.trajectory->trajectory_point()[static_cast<int>(i)]
            .path_point()
            .y() - pnc_loc.y;
    planning_marker.points.push_back(start_point);
  }

  marker_array_.markers.push_back(planning_marker);
}

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ControlNode)