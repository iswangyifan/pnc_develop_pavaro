/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/ros/control_node.h"

#include <iomanip>

#include "common/control_gflags.h"
#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/interface/ros/slave_topic.h"
#include "common/logger/glog_helper.h"
#include "common/logger.h"
#include "common/time/time.h"
#include "control_param_config.pb.h"
//#include "tf2/utils.h"
#include "pavaro/executor/timer.h"
#include "pavaro/lib/module_loader.h"


// zjc@20260819: Add version info 
#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

void ControlNode::DeclareParameter() {
  /*
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
  */
}

void ControlNode::LoadYamlConfig() {
/*
  this->get_parameter("proto_config_file_path", proto_config_file_path_);
  this->get_parameter("gflag_config_file_path", gflag_config_file_path_);
  this->get_parameter("scenario_lane_follow_config_file",
                      scenario_lane_follow_config_file_);
  this->get_parameter("truck_config_file", truck_config_file_);
  this->get_parameter("log_dir", log_dir_);
*/
  std::string config_path = _node->config() + "common/control_param_config.conf";
  ::apollo::os::computing::ModuleLoader module_loader;
  deepway::pnc::ControlParamConf config;
  bool res = module_loader.ReadConfig(config_path.c_str(), &config);
  if (!res) {
    AERROR << "read pnc config error." << config_path;
    return;
  }
  AINFO << "read control config: " << config_path;
  std::string control_config_base_path = _node->config();
  proto_config_file_path_ = control_config_base_path + config.proto_config_file_path();
  gflag_config_file_path_ = control_config_base_path + config.gflag_config_file_path();
  scenario_lane_follow_config_file_ = control_config_base_path + config.scenario_lane_follow_config_file();
  truck_config_file_ = control_config_base_path + config.truck_config_file();
  log_dir_ = config.log_dir();
  FLAGS_use_sim_time = config.use_sim_time();
}

void ControlNode::ResetFilePath() {

  deepway::control::FLAGS_control_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
  //this->get_parameter("use_sim_time", FLAGS_use_sim_time);
}

ControlNode::ControlNode() {
}

ControlNode::~ControlNode() {
  if (run_timer_id_ > 0) {
    apollo::os::computing::Timer::Instance()->RemoveTask(run_timer_id_);
    run_timer_id_ = 0;
  }
}

std::string ControlNode::SubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, subscribe " << topic << " instead of "
          << master_topic;
  }
  return topic;
}

std::string ControlNode::PubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, publish " << topic << " instead of " << master_topic;
  }
  return topic;
}

void ControlNode::GetTrajectory(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  planning_time_ = msg->common_header().timestamp_sec();
  ADEBUG << "Trajectory message received, num: "
         << msg->common_header().sequence_num()
         << ", path total time: " << msg->total_path_time() << " s, "
         << ", is replan: " << msg->is_replan()
         << ", trajectory type: " << (int)(msg->trajectory_type());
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
    ADEBUG << "planning timestamp: " << deepway::pnc::Time::NowInDateWithSec(msg->common_header().timestamp_sec());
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
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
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
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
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
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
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
//   std::lock_guard<std::mutex> lock(mutex_);
//   // ADEBUG << "GetTrailerDetectionInfo message received, num: "
//   //        << msg->common_header.sequence_num;
//   // ADEBUG << " receive time : " << std::fixed
//   //        << std::setprecision(10) << deepway::pnc::Time::NowInSeconds()
//   //        << " s.";
//   // ADEBUG << "GetTrailerDetectionInfo thread: "
//   //        << std::this_thread::get_id();
// }

// zjc@20260814: Add safety control topic
void ControlNode::GetSafetyControl(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg){
  std::lock_guard<std::mutex> lock(mutex_);
  // ADEBUG << "GetSafetyControl steering: " << msg->steering();
  // ADEBUG << "GetSafetyControl risk_type: " << msg->risk_type();
  // ADEBUG << "GetSafetyControl risk_level: " << msg->risk_level();
  // ADEBUG << "GetSafetyControl steering_rate: " << msg->steering_rate();
  // ADEBUG << "GetSafetyControl emergency_brake_required: " << msg->emergency_brake_required();
  // ADEBUG << "GetSafetyControl emergency_steering_required: " << msg->emergency_steering_required();

  SafetyOutputConversion(msg, safety_control_.get());
}

// zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
void ControlNode::GetSafetyGuardian(
    const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  // 此处safety_guardian_与msg均为safety_guardian_msgs::msg::SafetyGuardian类型，无需转换函数
  *safety_guardian_ = *msg;
}

void ControlNode::CreateReaders() {
  // 创建 Reentrant 类型的回调组
  //rclcpp::CallbackGroup::SharedPtr cb_group =
  //        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  
  // 配置订阅选项，指定使用上面创建的回调组
  //rclcpp::SubscriptionOptions sub_options;
  //sub_options.callback_group = cb_group;

  // 使用上述选项创建订阅，订阅消息
  const std::string trajectory_topic = SubTopic("/pnc/planning");
  trajectory_reader_ = _node->CreateSubscriber<planning_msgs::msg::Planning>(
      trajectory_topic, [this](const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
          this->GetTrajectory(msg);
      });

  const std::string localization_topic = SubTopic("/localization/output");
  localization_reader_ =
      _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
          localization_topic, [this](const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg){
              this->GetLocalization(msg);
          });

  const std::string chassis_topic = SubTopic("/data_interface/chassis/chassis_info");
  chassis_reader_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
      chassis_topic, [this](const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg){
          this->GetChassisInfo(msg);
      });

  const std::string vehicle_body_topic = SubTopic("/data_interface/chassis/vehicle_body");
  vehicle_body_reader_ =
  _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, [this](const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg){
              this->GetVehicleBodyInfo(msg);
          });

  // const std::string trailer_angle_topic =
  // "/perception/em/inner/lidar_trailer_detection"; int trailer_angle_qos = 10;
  // trailer_angle_reader_ =
  //     this->create_subscription<perception_em_msgs::msg::TrailerDetection>(
  //         trailer_angle_topic, trailer_angle_qos,
  //         std::bind(&ControlNode::GetTrailerDetectionInfo, this,
  //                   std::placeholders::_1));

  // zjc@20260814: Add safety control topic
  const std::string safety_control_topic = SubTopic("/pnc/safety_control");
  safety_control_reader_ = _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
      safety_control_topic, [this](const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg) {
          this->GetSafetyControl(msg);
      });

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  const std::string safety_guardian_topic = SubTopic("/pnc/safety_guardian");
  safety_guardian_reader_ =
      _node->CreateSubscriber<safety_guardian_msgs::msg::SafetyGuardian>(
          safety_guardian_topic,
          [this](const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg) {
              this->GetSafetyGuardian(msg);
      });
}

bool ControlNode::Init(const std::string& mode) {
  (void) mode;
  DeclareParameter();
  LoadYamlConfig();

  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  deepway::pnc::File::LogGflagConfig(gflag_config_file_path_);
  ResetFilePath();

  // static std::shared_ptr<deepway::pnc::GlogHelper> control_log_ptr{
  //     new deepway::pnc::GlogHelper{"Control"}};

  ADEBUG << "control Node Created!";
  AINFO << "control running on "
        << (IsMaster() ? "MASTER" : (IsSlave() ? "SLAVE" : "UNKNOWN"))
        << " board";


  // add time for logger
  // ADEBUG << std::fixed << "logger start time: "
  //        << deepway::pnc::Time::NowInDateWithSec(
  //               deepway::pnc::Time::NowInSeconds());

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

  // zjc@20260814: Add safety control topic
  safety_control_ = std::make_shared<deepway::pnc::SafetyOutput>();
  local_view_.safety_control = safety_control_;

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  safety_guardian_ = std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
  local_view_.safety_guardian = safety_guardian_;


  // Create Subscriptions
  CreateReaders();

  // Create Publisher
  const std::string control_topic = PubTopic("/pnc/control");
  //int control_topic_queue_length = 10;
  //control_writer_ = this->create_publisher<control_msgs::msg::Control>(
  //    control_topic, control_topic_queue_length);
  control_writer_ = _node->CreatePublisher<control_msgs::msg::Control>(control_topic);
  control_debug_pub_ = _node->CreatePublisher<control_msgs::msg::ControlDebug>(
      PubTopic("/pnc/control_debug"));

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
  //control_timer_ = rclcpp::create_timer(this, this->get_clock(),
  //                                      std::chrono::milliseconds(cycle_time),
  //                                      std::bind(&ControlNode::Run, this));
  auto timer_task = ::apollo::os::computing::Timer::Instance()->AddTask(
        [this] {this->Run();}, _node, std::chrono::milliseconds(cycle_time));
  if (timer_task != nullptr) {
      timer_task->set_name("run");
      run_timer_id_ = timer_task->id();
  }
  return true;
}

void ControlNode::Run() {
  const uint64_t now_sim_time_ns =
      static_cast<uint64_t>(deepway::pnc::Time::NowInNanoSeconds());
  if (now_sim_time_ns == last_run_sim_time_ns_) {
    return;
  }
  last_run_sim_time_ns_ = now_sim_time_ns;

  ADEBUG << "<========================Run Start========================>";
  std::lock_guard<std::mutex> lock(mutex_);
  const double start_time = deepway::pnc::Time::NowInSeconds();
  ADEBUG << "start_time: " << deepway::pnc::Time::NowInDateWithSec(start_time);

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

  // zjc@20260819: Add version info 
  control_command.mutable_header()->set_version(VERSION);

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
  auto msg = std::make_shared<control_msgs::msg::Control>();
  deepway::pnc::ControlConversion(control_command, msg);
  control_writer_->Publish(msg);
  ADEBUG << "ControlCommand has sent, wheel_torque :"
         << control_command.wheel_torque()
         << ", steering: " << control_command.steering()
         << ", decelerate: " << control_command.decelerate()
         << ", sequence_number: " << control_command.header().sequence_num();
  ADEBUG << "===> wheel torque: " << control_command.wheel_torque_isvalid() << ", " << msg->wheel_torque_isvalid();

  PublishControlDebug(local_view_, control_command);

  control_node_cost_time_ =
      (deepway::pnc::Time::NowInSeconds() - start_time) * 1000.0;
  if (control_node_cost_time_ > 15.0) {
    AWARN << "ControlNode time out :" << control_node_cost_time_ << " ms.";
  }
  ADEBUG << "cost time: " << control_node_cost_time_ << "\n";
}

void ControlNode::PublishControlDebug(
    const deepway::control::LocalView& local_view,
    const deepway::control::ControlCommand& control_command) {
  static uint32_t sequence_num = 0;
  auto control_debug = std::make_shared<control_msgs::msg::ControlDebug>();
  // control_debug.common_header.timestamp_sec = deepway::pnc::Time::NowInSeconds();
  control_debug->mutable_common_header()->set_timestamp_sec(planning_time_);
  control_debug->mutable_common_header()->set_module_name("control");
  control_debug->mutable_common_header()->set_sequence_num(sequence_num++);

  if (!local_view.trajectory->trajectory_point().empty()) {
    const size_t index = control_.Injector()->matched_point_index();
    const size_t start_index = (index - 100) < 0 ? 0 : (index - 100);
    const size_t end_index =
        (index + 100) < local_view.trajectory->trajectory_point().size() - 1
            ? (index + 100)
                : local_view.trajectory->trajectory_point().size() - 1;

    for (size_t i = start_index; i < end_index; ++i) {
      //common_msgs::msg::Point2D pt;
      auto* pt = control_debug->add_planning_trajectory();
      pt->set_x(local_view.trajectory->trajectory_point()[static_cast<int>(i)].path_point().x());
      pt->set_y(local_view.trajectory->trajectory_point()[static_cast<int>(i)].path_point().y());
      //control_debug.planning_trajectory.push_back(std::move(pt));
    }
  }

  if (control_command.debug().mpc_sl_debug().has_matched_position_point()) {
    control_debug->mutable_position_match_point()->set_x(control_command.debug()
                                   .mpc_sl_debug()
                                   .matched_position_point()
                                   .path_point().x());
    control_debug->mutable_position_match_point()->set_y(control_command.debug()
                                   .mpc_sl_debug()
                                   .matched_position_point()
                                   .path_point().y());
  }

  if (control_command.debug().mpc_sl_debug().has_matched_point()) {
    control_debug->mutable_time_match_point()->set_x(
        control_command.debug().mpc_sl_debug().matched_point().path_point().x());
    control_debug->mutable_time_match_point()->set_y(
        control_command.debug().mpc_sl_debug().matched_point().path_point().y());
  }

  if (!control_command.debug().mpc_debug().resample_trajectory().empty()) {
    for (int i = 0; i < control_command.debug().mpc_debug().predicted_trajectory().size(); ++i) {
      //common_msgs::msg::Point2D pt;
      auto* pt = control_debug->add_predicted_trajectory();
      pt->set_x(control_command.debug().mpc_debug()
                                        .predicted_trajectory()[i]
                                        .path_point().x());
      pt->set_y(control_command.debug().mpc_debug()
                                        .predicted_trajectory()[i]
                                        .path_point().y());

      //control_debug.predicted_trajectory.push_back(std::move(pt));
    }

    for (int i = 0; i < control_command.debug().mpc_debug().resample_trajectory().size(); ++i) {
      //common_msgs::msg::Point2D pt;
      auto* pt = control_debug->add_resample_trajectory();
      pt->set_x(control_command.debug().mpc_debug().resample_trajectory()[i]
                                    .path_point().x());
      pt->set_y(control_command.debug().mpc_debug().resample_trajectory()[i]
                                    .path_point().y());

      //control_debug.resample_trajectory.push_back(std::move(pt));
    }
  }

  if (!control_command.debug().mpc_sl_debug().resample_trajectory().empty()) {
    for (int i = 0; i < control_command.debug().mpc_sl_debug().predicted_trajectory().size(); ++i) {
      //common_msgs::msg::Point2D pt;
      auto* pt = control_debug->add_predicted_trajectory();
      pt->set_x(control_command.debug().mpc_sl_debug().predicted_trajectory()[i]
                                    .path_point().x());
      pt->set_y(control_command.debug().mpc_sl_debug().predicted_trajectory()[i]
                                    .path_point().y());

      //control_debug.predicted_trajectory.push_back(std::move(pt));
    }

    for (int i = 0; i < control_command.debug().mpc_sl_debug().resample_trajectory().size(); ++i) {
      //common_msgs::msg::Point2D pt;
      auto* pt = control_debug->add_resample_trajectory();
      pt->set_x(control_command.debug().mpc_sl_debug() .resample_trajectory()[i]
                                    .path_point().x());
      pt->set_y(control_command.debug().mpc_sl_debug().resample_trajectory()[i]
                                    .path_point().y());

      //control_debug.resample_trajectory.push_back(std::move(pt));
    }
  }
  control_debug_pub_->Publish(control_debug);
}

APOLLO_REGISTER_COMPONENT(ControlNode)
