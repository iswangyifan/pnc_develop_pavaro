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
#include "control/common/control_gflags.h"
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
}

void ControlNode::GetTrajectory(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  ADEBUG << "[ControlNode] Trajectory message received, num: "
         << msg->header.sequence_num;
  ADEBUG << "[ControlNode] Trajectory message received, sent time: "
         << std::fixed << std::setprecision(10) << msg->header.timestamp_sec;
  ADEBUG << "[ControlNode]  receive time : " << std::fixed
         << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
         << " s.";
  ADEBUG << "[ControlNode] GetTrajectory thread: "
         << std::this_thread::get_id();

  // convert msg to trajectory of local view
  std::lock_guard<std::mutex> lock(trajectory_mutex_);
  deepway::pnc::PlanningConversion(msg, &trajectory_);
}

void ControlNode::GetLocalization(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  ADEBUG << "[ControlNode] Localization message received, sent time: "
         << std::fixed << std::setprecision(10) << msg->header.timestamp_sec;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  ADEBUG << "[ControlNode] Localization message received, num: "
         << msg->header.sequence_num;

  // convert msg to localization of local view
  std::lock_guard<std::mutex> lock(localization_mutex_);
  LocalizationConversion(msg, &localization_);
  ADEBUG << "[ControlNode] localization x: " << localization_.position().x()
         << ", y: " << localization_.position().y()
         << ", heading: " << localization_.heading();
  ADEBUG << "[ControlNode] localization speed: "
         << localization_.linear_velocity().x();
  ADEBUG << "[ControlNode] GetLocalization thread: "
         << std::this_thread::get_id();
}

void ControlNode::GetBrakeInfo(
    const canbus_chassis_msgs::msg::BrakeInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] BrakeInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";

  // convert msg to chassis of local view
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  BrakeInfoConversion(msg, chassis_info_.mutable_brake_info());
  ADEBUG << "[ControlNode] GetBrakeInfo thread: " << std::this_thread::get_id();
}

void ControlNode::GetGearBoxInfo(
    const canbus_chassis_msgs::msg::GearBoxInfo::SharedPtr msg) {
  // chassis_info_.mutable_gear_info()->set_gearbox_actual(
  //     deepway::pnc::GearPosition::DRIVE);
  // chassis_info_.mutable_gear_info()->set_gearbox_command(
  //     deepway::pnc::GearPosition::DRIVE);
  // ADEBUG << "[ControlNode] GearBoxInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  GearBoxInfoConversion(msg, chassis_info_.mutable_gear_info());
  ADEBUG << "[ControlNode] GetGearBoxInfo thread: "
         << std::this_thread::get_id();
}

void ControlNode::GetSteerInfo(
    const canbus_chassis_msgs::msg::SteerInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] SteerInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  SteerInfoConversion(msg, chassis_info_.mutable_steer_info());
  ADEBUG << "[ControlNode] GetSteerInfo thread: " << std::this_thread::get_id();
}

void ControlNode::GetThrottleInfo(
    const canbus_chassis_msgs::msg::ThrottleInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] ThrottleInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  ThrottleInfoConversion(msg, chassis_info_.mutable_throttle_info());
  ADEBUG << "[ControlNode] GetThrottleInfo thread: "
         << std::this_thread::get_id();
}
void ControlNode::GetVehicleSpeedInfo(
    const canbus_chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] VehicleSpeedInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  VehicleSpeedInfoConversion(msg, chassis_info_.mutable_vehicle_speed_info());
  ADEBUG << "[ControlNode] GetVehicleSpeedInfo thread: "
         << std::this_thread::get_id();
}
void ControlNode::GetWheelSpeedInfo(
    const canbus_chassis_msgs::msg::WheelSpeedInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] WheelSpeedInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";

  ADEBUG << "[ControlNode] GetWheelSpeedInfo thread: "
         << std::this_thread::get_id();
}
void ControlNode::GetVehicleBodyInfo(
    const canbus_chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  // ADEBUG << "[ControlNode] VehicleBodyInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  std::lock_guard<std::mutex> lock(chassis_info_mutex_);
  VehicleBodyInfoConversion(msg, chassis_info_.mutable_vehicle_body_info());
  ADEBUG << "[ControlNode] GetVehicleBodyInfo thread: "
         << std::this_thread::get_id();
}

void ControlNode::GetTrailerDetectionInfo(
    const perception_em_msgs::msg::TrailerDetection::SharedPtr msg) {
  // ADEBUG << "[ControlNode] GetTrailerDetectionInfo message received, num: "
  //        << msg->header.sequence_num;
  // ADEBUG << "[ControlNode]  receive time : " << std::fixed
  //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
  //        << " s.";
  ADEBUG << "[ControlNode] GetTrailerDetectionInfo thread: "
         << std::this_thread::get_id();
}

void ControlNode::GetPad(const std_msgs::msg::String::SharedPtr msg) {}

void ControlNode::CreateReaders() {
  callback_group_traj_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto trajectory_opt = rclcpp::SubscriptionOptions();
  trajectory_opt.callback_group = callback_group_traj_;
  const std::string trajectory_topic = "/pnc/planning";
  int trajectory_qos = 1;
  trajectory_reader_ = this->create_subscription<planning_msgs::msg::Planning>(
      trajectory_topic, trajectory_qos,
      std::bind(&ControlNode::GetTrajectory, this, std::placeholders::_1),
      trajectory_opt);

  callback_group_loc_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto localization_opt = rclcpp::SubscriptionOptions();
  localization_opt.callback_group = callback_group_loc_;
  const std::string localization_topic = "/localization/output";
  int localization_qos = 1;
  localization_reader_ =
      this->create_subscription<localization_msgs::msg::LocalizeOutput>(
          localization_topic, localization_qos,
          std::bind(&ControlNode::GetLocalization, this, std::placeholders::_1),
          localization_opt);

  callback_group_brake_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto brake_opt = rclcpp::SubscriptionOptions();
  brake_opt.callback_group = callback_group_brake_;
  const std::string brake_topic = "/data_interface/chassis/brake";
  int brake_qos = 1;
  brake_reader_ = this->create_subscription<canbus_chassis_msgs::msg::BrakeInfo>(
      brake_topic, brake_qos,
      std::bind(&ControlNode::GetBrakeInfo, this, std::placeholders::_1),
      brake_opt);

  callback_group_gear_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto gear_box_opt = rclcpp::SubscriptionOptions();
  gear_box_opt.callback_group = callback_group_gear_;
  const std::string gear_box_topic = "/data_interface/chassis/gear";
  int gear_box_qos = 1;
  gear_box_reader_ = this->create_subscription<canbus_chassis_msgs::msg::GearBoxInfo>(
      gear_box_topic, gear_box_qos,
      std::bind(&ControlNode::GetGearBoxInfo, this, std::placeholders::_1),
      brake_opt);

  callback_group_throttle_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto throttle_opt = rclcpp::SubscriptionOptions();
  throttle_opt.callback_group = callback_group_throttle_;
  const std::string throttle_topic = "/data_interface/chassis/throttle";
  int throttle_qos = 1;
  throttle_reader_ = this->create_subscription<canbus_chassis_msgs::msg::ThrottleInfo>(
      throttle_topic, throttle_qos,
      std::bind(&ControlNode::GetThrottleInfo, this, std::placeholders::_1),
      brake_opt);

  callback_group_steer_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto steer_opt = rclcpp::SubscriptionOptions();
  steer_opt.callback_group = callback_group_steer_;
  const std::string steer_topic = "/data_interface/chassis/steer";
  int steer_qos = 1;
  steer_reader_ = this->create_subscription<canbus_chassis_msgs::msg::SteerInfo>(
      steer_topic, steer_qos,
      std::bind(&ControlNode::GetSteerInfo, this, std::placeholders::_1),
      brake_opt);

  callback_group_vehicle_speed_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto vehicle_speed_opt = rclcpp::SubscriptionOptions();
  vehicle_speed_opt.callback_group = callback_group_vehicle_speed_;
  const std::string vehicle_speed_topic = "/data_interface/chassis/vehicle_speed";
  int vehicle_speed_qos = 1;
  vehicle_speed_reader_ =
      this->create_subscription<canbus_chassis_msgs::msg::VehicleSpeedInfo>(
          vehicle_speed_topic, vehicle_speed_qos,
          std::bind(&ControlNode::GetVehicleSpeedInfo, this,
                    std::placeholders::_1),
          brake_opt);

  callback_group_wheel_speed_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto wheel_speed_opt = rclcpp::SubscriptionOptions();
  wheel_speed_opt.callback_group = callback_group_wheel_speed_;
  const std::string wheel_speed_topic = "/data_interface/chassis/wheel_speed";
  int wheel_speed_qos = 1;
  wheel_speed_reader_ =
      this->create_subscription<canbus_chassis_msgs::msg::WheelSpeedInfo>(
          wheel_speed_topic, wheel_speed_qos,
          std::bind(&ControlNode::GetWheelSpeedInfo, this,
                    std::placeholders::_1),
          brake_opt);

  callback_group_vehicle_body_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto vehicle_body_opt = rclcpp::SubscriptionOptions();
  vehicle_body_opt.callback_group = callback_group_vehicle_body_;
  const std::string vehicle_body_topic = "/data_interface/chassis/vehicle_body";
  int vehicle_body_qos = 1;
  vehicle_body_reader_ =
      this->create_subscription<canbus_chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, vehicle_body_qos,
          std::bind(&ControlNode::GetVehicleBodyInfo, this,
                    std::placeholders::_1),
          brake_opt);

  callback_group_trailer_angle_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto trailer_angle_opt = rclcpp::SubscriptionOptions();
  trailer_angle_opt.callback_group = callback_group_trailer_angle_;
  const std::string trailer_angle_topic = "/em/trailer_angle";
  int trailer_angle_qos = 1;
  trailer_angle_reader_ =
      this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
          trailer_angle_topic, trailer_angle_qos,
          std::bind(&ControlNode::GetTrailerDetectionInfo, this,
                    std::placeholders::_1),
          brake_opt);
}

bool ControlNode::Init() {
  // Create Subscriptions
  CreateReaders();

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

  // generate pseudo trajectory
  if (deepway::control::FLAGS_control_test_by_pseudo_trajectory) {
    ADEBUG << "[ControlNode]  generate trajectory start time : " << std::fixed
           << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
           << " s.";
    // trajectory_generator_.GenerateStraightTrajectoryConstSpeed();
    // trajectory_generator_.GenerateStraightTrajectoryAcc();

    // trajectory_generator_.GenerateStraightTrajectoryByHybridAStar();

    // trajectory_generator_.GenerateCircularMotionTrajectoryConstSpeed();
    // trajectory_generator_.GenerateCircularMotionTrajectoryAcc();

    // trajectory_generator_.GenerateSineWaveTrajectoryConstSpeed();
    // trajectory_generator_.GenerateSineWaveTrajectoryAcc();
    // trajectory_generator_.GenerateSineWaveTrajectoryAccHighSpeed();

    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeed();
    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryConstSpeedB();
    // trajectory_generator_.GenerateDoubleLaneChangeTrajectoryAcc();

    trajectory_generator_.GenerateTrajectoryByFiveOrderSplines();

    ADEBUG << "[ControlNode]  generate trajectory end time : " << std::fixed
           << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
           << " s.";
  }

  callback_group_control_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);

  control_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(20),
      std::bind(&ControlNode::Run, this), callback_group_control_);

  return true;
}

void ControlNode::Run() {
  const double start_time = deepway::pnc::Time::NowInSeconds();
  ADEBUG << "[ControlNode] Run thread: " << std::this_thread::get_id();
  // receive localization
  {
    std::lock_guard<std::mutex> lock(localization_mutex_);
    if (!localization_.has_position()) {
      AERROR << "[ControlNode] Localization info not received!";
      return;
    } else {
      local_view_.localization =
          std::make_shared<deepway::pnc::Localization>(localization_);
    }
  }
  // receive chassis info
  {
    std::lock_guard<std::mutex> lock(chassis_info_mutex_);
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
    local_view_.chassis_info =
        std::make_shared<deepway::pnc::ChassisInfo>(chassis_info_);
    local_view_.trailer_detection =
        std::make_shared<deepway::pnc::TrailerDetection>();
  }

  if (deepway::control::FLAGS_control_test_by_pseudo_trajectory) {
    trajectory_ = trajectory_generator_.Trajectory();
  }

  // receive trajectory
  {
    std::lock_guard<std::mutex> lock(trajectory_mutex_);
    if (trajectory_.trajectory_point().empty()) {
      AERROR << "[ControlNode] planning trajectory not received!";
      return;
    } else {
      local_view_.trajectory =
          std::make_shared<deepway::planning::ADCTrajectory>(trajectory_);
    }
  }

  if (fist_time_cal_) {
    control_node_start_time_ = start_time;
    pre_data_recorder_time_ = start_time - 0.02;
    fist_time_cal_ = false;
  }

  data_recorder_time_ = start_time - control_node_start_time_;
  ADEBUG << "[ControlNode] now_time: " << data_recorder_time_ << " s.";
  ADEBUG << "[ControlNode] now_time real : " << std::fixed
         << std::setprecision(10) << start_time << " s.";
  control_command_.mutable_debug()->set_record_time(data_recorder_time_);

  const double control_cycle_time = start_time - pre_data_recorder_time_;
  ADEBUG << "[ControlNode]  control_cycle_time: " << control_cycle_time * 1000.0
         << " ms.";
  pre_data_recorder_time_ = start_time;

  control_.Proc(local_view_, &control_command_);

  control_command_.mutable_debug()->mutable_pre_debug()->set_test_1(
      control_cycle_time * 1000.0);  // for debug

  // visualization_debug
  const double visualization_debug_time =
      deepway::pnc::Time::NowInMilliSeconds();
  ControlVisualization(&control_command_);
  ADEBUG << "[ControlNode] visualization_debug_time:"
         << deepway::pnc::Time::NowInMilliSeconds() - visualization_debug_time
         << " ms.";

  control_msgs::msg::Control msg;
  deepway::pnc::ControlConversion(control_command_, &msg);
  control_writer_->publish(std::move(msg));
  ADEBUG << "[ControlNode] ControlCommand has sent, acc :"
         << control_command_.acceleration()
         << ", steering: " << control_command_.steering();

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

void ControlNode::ControlVisualization(
    deepway::control::ControlCommand* const control_command) {
  auto resample_trajectory =
      control_command->debug().mpc_debug().resample_trajectory();
  auto predicted_trajectory =
      control_command->debug().mpc_debug().predicted_trajectory();
  if (predicted_trajectory.size() < 1) {
    return;
  }

  control_command->mutable_visualization_debug()->Clear();
  // x and y position
  deepway::pnc::Chart* chart_x_y =
      control_command->mutable_visualization_debug()->add_charts();
  chart_x_y->set_title("x_y_resample_vs_predicted");
  chart_x_y->mutable_options()->mutable_x()->set_min(-1.0);
  chart_x_y->mutable_options()->mutable_x()->set_max(11.0);
  chart_x_y->mutable_options()->mutable_x()->set_label_string("x(m)");
  chart_x_y->mutable_options()->mutable_y()->set_min(-2.0);
  chart_x_y->mutable_options()->mutable_y()->set_max(2.0);
  chart_x_y->mutable_options()->mutable_y()->set_label_string("y(m)");

  deepway::pnc::Line* line_resample = chart_x_y->add_line();
  line_resample->set_label("resample");
  (*line_resample->mutable_properties())["color"] = "k";
  for (const auto& pt : resample_trajectory) {
    deepway::pnc::Point2D* point2d = line_resample->add_point();
    point2d->set_x(pt.path_point().x());
    point2d->set_y(pt.path_point().y());
  }
  deepway::pnc::Line* line_predicted = chart_x_y->add_line();
  line_predicted->set_label("predicted");
  (*line_predicted->mutable_properties())["color"] = "r";
  for (const auto& pt : predicted_trajectory) {
    deepway::pnc::Point2D* point2d = line_predicted->add_point();
    point2d->set_x(pt.path_point().x());
    point2d->set_y(pt.path_point().y());
  }

  // theta
  deepway::pnc::Chart* chart_theta =
      control_command->mutable_visualization_debug()->add_charts();
  chart_theta->set_title("theta_resample_vs_predicted");
  chart_theta->mutable_options()->mutable_x()->set_min(0);
  chart_theta->mutable_options()->mutable_x()->set_max(0.5);
  chart_theta->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_theta->mutable_options()->mutable_y()->set_label_string("heading(rad)");
  chart_theta->mutable_options()->mutable_y()->set_min(-1.0);
  chart_theta->mutable_options()->mutable_y()->set_max(1.0);

  deepway::pnc::Line* line_resample_theta = chart_theta->add_line();
  line_resample_theta->set_label("resample");
  (*line_resample_theta->mutable_properties())["color"] = "k";
  deepway::pnc::Line* line_predicted_theta = chart_theta->add_line();
  line_predicted_theta->set_label("predicted");
  (*line_predicted_theta->mutable_properties())["color"] = "r";

  for (size_t i = 0; i < predicted_trajectory.size(); i++) {
    deepway::pnc::Point2D* point2d = line_resample_theta->add_point();
    point2d->set_x(predicted_trajectory[i].relative_time());
    point2d->set_y(resample_trajectory[i].path_point().theta());

    deepway::pnc::Point2D* point = line_predicted_theta->add_point();
    point->set_x(predicted_trajectory[i].relative_time());
    point->set_y(predicted_trajectory[i].path_point().theta());
  }

  // speed
  deepway::pnc::Chart* chart_speed =
      control_command->mutable_visualization_debug()->add_charts();
  chart_speed->set_title("speed_resample_vs_predicted");
  chart_speed->mutable_options()->mutable_x()->set_min(0);
  chart_speed->mutable_options()->mutable_x()->set_max(0.5);
  chart_speed->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_speed->mutable_options()->mutable_y()->set_label_string("speed(m/s)");
  const double max_speed =
      resample_trajectory[0].v() >
              resample_trajectory[resample_trajectory.size() - 1].v()
          ? resample_trajectory[0].v()
          : resample_trajectory[resample_trajectory.size() - 1].v();
  const double min_speed =
      resample_trajectory[0].v() <
              resample_trajectory[resample_trajectory.size() - 1].v()
          ? resample_trajectory[0].v()
          : resample_trajectory[resample_trajectory.size() - 1].v();
  chart_speed->mutable_options()->mutable_y()->set_min(min_speed - 2.0);
  chart_speed->mutable_options()->mutable_y()->set_max(max_speed + 2.0);

  deepway::pnc::Line* line_resample_speed = chart_speed->add_line();
  line_resample_speed->set_label("resample");
  (*line_resample_speed->mutable_properties())["color"] = "k";

  deepway::pnc::Line* line_predicted_speed = chart_speed->add_line();
  line_predicted_speed->set_label("predicted");
  (*line_predicted_speed->mutable_properties())["color"] = "r";

  for (size_t i = 0; i < predicted_trajectory.size(); i++) {
    deepway::pnc::Point2D* point2d = line_resample_speed->add_point();
    point2d->set_x(predicted_trajectory[i].relative_time());
    point2d->set_y(resample_trajectory[i].v());

    deepway::pnc::Point2D* point = line_predicted_speed->add_point();
    point->set_x(predicted_trajectory[i].relative_time());
    point->set_y(predicted_trajectory[i].v());
  }

  // acceleration
  deepway::pnc::Chart* chart_acceleration =
      control_command->mutable_visualization_debug()->add_charts();
  chart_acceleration->set_title("acceleration_resample_vs_predicted");
  chart_acceleration->mutable_options()->mutable_x()->set_min(0);
  chart_acceleration->mutable_options()->mutable_x()->set_max(0.5);
  chart_acceleration->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_acceleration->mutable_options()->mutable_y()->set_label_string(
      "acceleration(m/s2)");
  const double max_acc =
      resample_trajectory[1].a() >
              resample_trajectory[resample_trajectory.size() - 1].a()
          ? resample_trajectory[1].a()
          : resample_trajectory[resample_trajectory.size() - 1].a();
  const double min_acc =
      resample_trajectory[1].a() <
              resample_trajectory[resample_trajectory.size() - 1].a()
          ? resample_trajectory[1].a()
          : resample_trajectory[resample_trajectory.size() - 1].a();
  chart_acceleration->mutable_options()->mutable_y()->set_min(min_acc - 0.5);
  chart_acceleration->mutable_options()->mutable_y()->set_max(max_acc + 0.5);

  deepway::pnc::Line* line_resample_acc = chart_acceleration->add_line();
  line_resample_acc->set_label("resample");
  (*line_resample_acc->mutable_properties())["color"] = "k";

  deepway::pnc::Line* line_predicted_acc = chart_acceleration->add_line();
  line_predicted_acc->set_label("predicted");
  (*line_predicted_acc->mutable_properties())["color"] = "r";

  for (size_t i = 1; i < predicted_trajectory.size(); i++) {
    deepway::pnc::Point2D* point2d = line_resample_acc->add_point();
    point2d->set_x(predicted_trajectory[i].relative_time());
    point2d->set_y(resample_trajectory[i].a());

    deepway::pnc::Point2D* point = line_predicted_acc->add_point();
    point->set_x(predicted_trajectory[i].relative_time());
    point->set_y(predicted_trajectory[i].a());
  }

  // command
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
  const int32_t start_index = (index - 100) < 0 ? 0 : (index - 100);
  const int32_t end_index =
      (index + 100) < local_view.trajectory->trajectory_point().size() - 1
          ? (index + 100)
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
  //      control_command.debug().mpc_debug().predicted_trajectory().size() -
  //      1;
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
