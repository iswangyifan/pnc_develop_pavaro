/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/ros/planning_node.h"

#include <chrono>
#include <iostream>
#include <iomanip>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/interface/ros/slave_topic.h"
#include "common/logger/glog_helper.h"
#include "common/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "common/planning_gflags/planning_gflags.h"
#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"
#include "pnc_map/data_pool.h"
//#include "tf2/LinearMath/Quaternion.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "pavaro/executor/timer.h"
#include "pavaro/lib/module_loader.h"
#include "planning_param_config.pb.h"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

PlanningNode::PlanningNode() {

}
PlanningNode::~PlanningNode() {
  if (planning_timer_id > 0) {
    apollo::os::computing::Timer::Instance()->RemoveTask(planning_timer_id);
    planning_timer_id = 0;
  }
}

std::string PlanningNode::SubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, subscribe " << topic << " instead of "
          << master_topic;
  }
  return topic;
}

std::string PlanningNode::PubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, publish " << topic << " instead of " << master_topic;
  }
  return topic;
}

bool PlanningNode::Init(const std::string& mode) {
  (void) mode;
  DeclareParameter();
  // First Load Yaml file!
  LoadYamlConfig();
  // Second Init glog!
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  deepway::pnc::File::LogGflagConfig(gflag_config_file_path_);
  ResetFilePath();
  InitLocalView();
  // static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr{
  //     new deepway::pnc::GlogHelper{"planning"}};
  AINFO << "planning Node Created!";
  AINFO << "planning running on "
        << (IsMaster() ? "MASTER" : (IsSlave() ? "SLAVE" : "UNKNOWN"))
        << " board";
  // 算法层没有 ComponentBase，板角色在这里写一次给它读。
  deepway::pnc::SetSlaveBoard(IsSlave());
  planning_.Init(proto_config_file_path_);
  // Create Subscriptions
  // 1. Subscripte prediction
  std::string prediction_topic = SubTopic("/perception/em/prediction");
  sub_prediction_ =
      _node->CreateSubscriber<perception_em_msgs::msg::PredictionObstacles>(
          prediction_topic, [this](const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
               this->prediction_callback(msg);
          });

  // 2. Subscripte trailer detection
  std::string trailer_detection_topic =
      SubTopic("/perception/em/inner/lidar_trailer_detection");
  sub_trailer_detection_ =
      _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
          trailer_detection_topic, [this](const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
               this->trailer_detection_callback(msg);
          });

  // 3. Subscripte em lanes
  std::string emlanes_topic = SubTopic("/perception/em/lanes");
  sub_emlanes_ = _node->CreateSubscriber<perception_em_msgs::msg::EmLanes>(
      emlanes_topic, [this](const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg) {
           this->emlanes_callback(msg);
      });

  // 4. Subscripte localization
  std::string localization_topic = SubTopic("/localization/output");
  sub_localization_ =
      _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
          localization_topic, [this](const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
              this->localization_callback(msg);
          });

  std::string v2v_localization_topic = SubTopic("/v2v/localization/output");
  sub_v2v_localization_ =
      _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
          v2v_localization_topic,
          [this](const std::shared_ptr<localization_msgs::msg::LocalizeOutput>&
                     msg) { this->v2v_localization_callback(msg); });

  // 5. Subscripte chassis
  std::string chassis_info_topic = SubTopic("/data_interface/chassis/chassis_info");
  sub_chassis_info_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
      chassis_info_topic, [this](const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
           this->chassis_info_callback(msg);
      });

  std::string vehicle_body_topic = SubTopic("/data_interface/chassis/vehicle_body");
  sub_vehicle_body_ =
      _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, [this](const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
              this->vehicle_body_callback(msg);
          });
  // 6. Subscripte panel cmd
  std::string panel_cmd_topic = "/pnc/panel_cmd";
  sub_panel_cmd_ = _node->CreateSubscriber<geometry_msgs::msg::PoseStamped>(
      panel_cmd_topic, [this](const std::shared_ptr<geometry_msgs::msg::PoseStamped>& msg) {
          this->panel_cmd_callback(msg);
      });
  // 7. Subscripte destination
  std::string routing_topic = "/map/routing";
  sub_routing_ = _node->CreateSubscriber<routing_msgs::msg::RoutingInfo>(
      routing_topic, [this](const std::shared_ptr<routing_msgs::msg::RoutingInfo>& msg) {
          this->routing_callback(msg);
      });
  
  // 8. Subscripte traffic lights
  std::string traffic_lights_topic = SubTopic("/perception/nn/tlr");
  sub_traffic_lights_ = _node->CreateSubscriber<perception_nn_msgs::msg::Objects>(
    traffic_lights_topic, [this](const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg) {
         this->traffic_lights_callback(msg);
    });

  // 9. Subscripte lead vehicle
  std::string lead_vehicle_topic = SubTopic("/perception/em/predictionleadervehicle");
  sub_lead_vehicles_ = _node->CreateSubscriber<perception_em_msgs::msg::PredictionLeadVehicles>(
    lead_vehicle_topic, 
    std::bind(&PlanningNode::lead_vehilces_callback, this, std::placeholders::_1));

  // 10. Subscribe platoon state
  std::string platoon_state_topic = SubTopic("/psc/state_output");
  sub_platoon_state_ = _node->CreateSubscriber<platoon_control_msgs::msg::PlatoonState>(
          platoon_state_topic, [this](const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg) {
               this->platoon_state_callback(msg);
          });

  // 11. Subscribe vehicle mass
  std::string control_topic = SubTopic("/pnc/control");
  sub_control_ = _node->CreateSubscriber<control_msgs::msg::Control>(
          control_topic,
          std::bind(&PlanningNode::control_callback, this,
                    std::placeholders::_1));

  // 从板额外订阅主板的 /pnc/control，用来判断主板是否还在控车
  if (IsSlave()) {
    sub_master_control_ =
        _node->CreateSubscriber<control_msgs::msg::Control>(
            "/pnc/control",
            std::bind(&PlanningNode::master_control_callback, this,
                      std::placeholders::_1));
  }

  std::string safety_control_topic = SubTopic("/pnc/safety_control");
  sub_safety_control_ =
      _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
          safety_control_topic,
          std::bind(&PlanningNode::safety_control_callback, this,
                    std::placeholders::_1));

  const std::string safety_guardian_topic = SubTopic("/pnc/safety_guardian");
  sub_safety_guardian_ =
      _node->CreateSubscriber<safety_guardian_msgs::msg::SafetyGuardian>(
          safety_guardian_topic,
          std::bind(&PlanningNode::safety_guardian_callback, this,
                    std::placeholders::_1));

  std::string occ_topic = SubTopic("/perception/em/occ_polygons");
  sub_occ_ = _node->CreateSubscriber<perception_em_msgs::msg::OccObstacles>(
          occ_topic,
          std::bind(&PlanningNode::occ_callback, this,
                    std::placeholders::_1));           

  // 12. Susbcribe toll gate barrier arm status
  std::string toll_access_topic = SubTopic("/perception/nn/tan");
  sub_toll_access_ =
      _node->CreateSubscriber<perception_nn_msgs::msg::TollAccess>(
          toll_access_topic,
          [this](
              const std::shared_ptr<perception_nn_msgs::msg::TollAccess>& msg) {
            this->toll_access_callback(msg);
          });

  // Create Publisher
  std::string planning_topic = PubTopic("/pnc/planning");
  pub_planning_ =
      _node->CreatePublisher<planning_msgs::msg::Planning>(planning_topic);
  
  std::string ref_lines_topic = PubTopic("/pnc/ref_lines");
  pub_ref_lines_=
      _node->CreatePublisher<planning_msgs::msg::ReferenceLines>(ref_lines_topic);

  // std::string occ_cluster_topic = "/pnc/occ_cluster";
  // pub_occ_cluster_ =
  //     _node->CreatePublisher<planning_msgs::msg::OccCluster>(occ_cluster_topic);
  
  // Create Timer
  int cycle_time = static_cast<int>(1.0 / deepway::planning::FLAGS_planning_loop_rate * 1000.0);
  auto timer_task = ::apollo::os::computing::Timer::Instance()->AddTask(
        [this] {this->Run();}, _node, std::chrono::milliseconds(cycle_time));
  if (timer_task != nullptr) {
      timer_task->set_name("run");
      planning_timer_id = timer_task->id();
  }
  // Init planner

  return true;
}

void PlanningNode::InitLocalView() {
  local_view_.prediction_obstacles =
      std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.chassis_info = std::make_shared<deepway::pnc::ChassisInfo>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.v2v_localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.trailer_detection =
      std::make_shared<deepway::pnc::TrailerDetection>();
  local_view_.em_lanes = std::make_shared<deepway::pnc::EmLanes>();
  local_view_.routing = std::make_shared<deepway::pnc::Routing>();
  local_view_.HNP_status = std::make_shared<deepway::pnc::HNPStatus>();
  local_view_.lane_change_by_paddle =
      std::make_shared<deepway::planning::LaneChangeByPaddle>();
  local_view_.traffic_lights = std::make_shared<deepway::pnc::TrafficLights>();
  local_view_.toll_access = std::make_shared<deepway::pnc::TollAccess>();
  local_view_.lead_vehicles = std::make_shared<deepway::pnc::LeadVehicles>();
  local_view_.follow_vehicle = std::make_shared<deepway::pnc::FollowVehicle>();
  local_view_.platoon_state = std::make_shared<deepway::pnc::PlatoonState>();
  local_view_.control_command = std::make_shared<deepway::control::ControlCommand>();
  local_view_.safety_output = std::make_shared<deepway::pnc::SafetyOutput>();
  local_view_.occ_obstacles = std::make_shared<deepway::pnc::EmOccObstacles>();
}

void PlanningNode::DeclareParameter() {
/*
  this->declare_parameter<std::string>("proto_config_file_path", "");
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("scenario_lane_follow_config_file", "");
  this->declare_parameter<std::string>("scenario_ramp_config_file", "");
  this->declare_parameter<std::string>("scenario_platoon_config_file", "");
  this->declare_parameter<std::string>(
      "scenario_emergency_pull_over_config_file", "");
  this->declare_parameter<std::string>("scenario_emergency_stop_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_vehicle_follow_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_adaptive_cruise_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_integrated_cruise_config_file",
                                       "");
  this->declare_parameter<std::string>("scenario_interactive_config_file", "");                                  
  this->declare_parameter<std::string>("lane_decider_default_config_file", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<std::string>("log_dir", "");
  this->declare_parameter<std::string>("pnc_map_config_file", "");

  this->declare_parameter<std::string>("pattern_autonomy_config_file", "");
  this->declare_parameter<std::string>("pattern_platoon_config_file", "");
  this->declare_parameter<std::string>("pattern_level_two_plus_config_file", "");
  this->declare_parameter<std::string>("pattern_fsm_config_file", "");
*/
}

void PlanningNode::LoadYamlConfig() {
  std::string config_path = _node->config() + "/common/planning_param.conf";
  ::apollo::os::computing::ModuleLoader module_loader;
  deepway::pnc::PlanningParamConf config;
  bool res = module_loader.ReadConfig(config_path.c_str(), &config);
  if (!res) {
    AERROR << "read pnc planning config error." << config_path;
    return;
  }
  std::string planning_base_path = _node->config();
  proto_config_file_path_ = planning_base_path + config.proto_config_file_path();
  gflag_config_file_path_ = planning_base_path + config.gflag_config_file_path();
  scenario_lane_follow_config_file_ = planning_base_path + config.scenario_lane_follow_config_file();
  scenario_ramp_config_file_ = planning_base_path + config.scenario_ramp_config_file();
  scenario_platoon_config_file_ = planning_base_path + config.scenario_platoon_config_file();
  scenario_emergency_pull_over_config_file_ = planning_base_path + config.scenario_emergency_pull_over_config_file();
  scenario_emergency_stop_config_file_ = planning_base_path + config.scenario_emergency_stop_config_file();
  lane_decider_default_config_file_ = planning_base_path + config.lane_decider_default_config_file();
  truck_config_file_ = planning_base_path + config.truck_config_file();
  scenario_vehicle_follow_config_file_ = planning_base_path + config.scenario_vehicle_follow_config_file();
  scenario_adaptive_cruise_config_file_ = planning_base_path + config.scenario_adaptive_cruise_config_file();
  scenario_integrated_cruise_config_file_ = planning_base_path + config.scenario_integrated_cruise_config_file();
  scenario_interactive_config_file_ = planning_base_path + config.scenario_interactive_config_file();
  log_dir_ = config.log_dir();
  deepway::planning::FLAGS_pnc_map_config_file = planning_base_path + config.pnc_map_config_file();
  pattern_autonomy_config_file_ = planning_base_path + config.pattern_autonomy_config_file();
  pattern_platoon_config_file_ = planning_base_path + config.pattern_platoon_config_file();
  pattern_fsm_config_file_ = planning_base_path + config.pattern_fsm_config_file();
  FLAGS_use_sim_time = config.use_sim_time();
  FLAGS_occ_config_file = planning_base_path + config.occ_config_file();
  deepway::planning::FLAGS_scenario_platoon_toll_gate_config_file = 
      planning_base_path + config.scenario_platoon_toll_gate_config_file();
}

void PlanningNode::ResetFilePath() {
  deepway::planning::FLAGS_scenario_lane_follow_config_file =
      scenario_lane_follow_config_file_;
  deepway::planning::FLAGS_scenario_ramp_config_file =
      scenario_ramp_config_file_;
  deepway::planning::FLAGS_scenario_platoon_config_file =
      scenario_platoon_config_file_;
  deepway::planning::FLAGS_scenario_emergency_pull_over_config_file =
      scenario_emergency_pull_over_config_file_;
  deepway::planning::FLAGS_scenario_emergency_stop_config_file =
      scenario_emergency_stop_config_file_;
  deepway::planning::FLAGS_scenario_vehicle_follow_config_file =
      scenario_vehicle_follow_config_file_;
  deepway::planning::FLAGS_scenario_adaptive_cruise_config_file =
      scenario_adaptive_cruise_config_file_;
  deepway::planning::FLAGS_scenario_integrated_cruise_config_file =
      scenario_integrated_cruise_config_file_;
  deepway::planning::FLAGS_scenario_interactive_config_file =    
      scenario_interactive_config_file_;
  deepway::planning::FLAGS_lane_decider_default_config_file =
      lane_decider_default_config_file_;
  FLAGS_truck_config_file = truck_config_file_;
  FLAGS_log_dir = log_dir_;
  //this->get_parameter("use_sim_time", FLAGS_use_sim_time);
  //this->get_parameter<std::string>("pnc_map_config_file", 
  //    deepway::planning::FLAGS_pnc_map_config_file);

  deepway::planning::FLAGS_pattern_autonomy_config_file =
      pattern_autonomy_config_file_;
  deepway::planning::FLAGS_pattern_platoon_config_file =
      pattern_platoon_config_file_;
  deepway::planning::FLAGS_pattern_level_two_plus_config_file =
      pattern_level_two_plus_config_file_;
  deepway::planning::FLAGS_pattern_fsm_config_file =
      pattern_fsm_config_file_;
}

void PlanningNode::prediction_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::prediction_obstacles_mutex);
  deepway::pnc::PredictionConversion(msg,
                                     local_view_.prediction_obstacles.get());
}

void PlanningNode::lead_vehilce_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::lead_vehicles_mutex);
  deepway::pnc::LeadVehiclesConversion(
      msg, local_view_.lead_vehicles.get());
}

// void PlanningNode::follow_vehicle_callback() {
//   deepway::pnc::FollowVehiclesConversion(msg,local_view_.follow_vehicle.get());
// }

void PlanningNode::lead_vehilces_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::lead_vehicles_mutex);
  deepway::pnc::LeadVehiclesConversion(
      msg, local_view_.lead_vehicles.get());
}

void PlanningNode::platoon_state_callback(
    const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::platoon_state_mutex);
  deepway::pnc::PlatoonStateConversion(msg, local_view_.platoon_state.get());
}

void PlanningNode::control_callback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::control_mutex);
  deepway::pnc::ControlConversion(msg, local_view_.control_command.get());
}

void PlanningNode::master_control_callback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  (void)msg;
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::master_control_mutex);
  local_view_.master_control_time = deepway::pnc::Time::NowInSeconds();
}

void PlanningNode::safety_control_callback(
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::safety_output_mutex);
  deepway::pnc::SafetyOutputConversion(msg, local_view_.safety_output.get());
}

void PlanningNode::safety_guardian_callback(
    const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg) {
  const bool emergency_steering =
      msg && msg->has_control() &&
      msg->control().has_emergency_steering_required() &&
      msg->control().emergency_steering_required();
  const bool emergency_brake =
      msg && msg->has_control() &&
      msg->control().has_emergency_brake_required() &&
      msg->control().emergency_brake_required();
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::safety_guardian_mutex);
  local_view_.safety_guardian_request.emergency_steering_required =
      emergency_steering;
  local_view_.safety_guardian_request.emergency_brake_required =
      emergency_brake;
}

void PlanningNode::trailer_detection_callback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::trailer_detection_mutex);
  deepway::pnc::TrailerDetectionConversion(msg,
                                           local_view_.trailer_detection.get());
}

void PlanningNode::emlanes_callback(
    const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::em_lanes_mutex);
  deepway::pnc::EmLanesConversion(msg, local_view_.em_lanes.get());
}

void PlanningNode::localization_callback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  // loc in vehicle coodinate
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::localization_mutex);
  deepway::pnc::LocalizationConversion(msg, local_view_.localization.get());
}

void PlanningNode::v2v_localization_callback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  // loc in vehicle coodinate
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::v2v_localization_mutex);
  deepway::pnc::LocalizationConversion(msg, local_view_.v2v_localization.get());
}

void PlanningNode::chassis_info_callback(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::chassis_info_mutex);
  deepway::pnc::BrakeInfoConversion(
      msg, local_view_.chassis_info->mutable_brake_info());
  deepway::pnc::ThrottleInfoConversion(
      msg, local_view_.chassis_info->mutable_throttle_info());
  deepway::pnc::SteerInfoConversion(
      msg, local_view_.chassis_info->mutable_steer_info());
  deepway::pnc::VehicleSpeedInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_speed_info());
  deepway::pnc::GearBoxInfoConversion(
      msg, local_view_.chassis_info->mutable_gear_info());
}

void PlanningNode::vehicle_body_callback(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  std::unique_lock<std::shared_mutex> lock_veh_body(
      deepway::planning::LocalView::chassis_info_vehiclebody_mutex);
  deepway::pnc::VehicleBodyInfoConversion(
      msg, local_view_.chassis_info->mutable_vehicle_body_info());

  std::unique_lock<std::shared_mutex> lock_hnp_status(
      deepway::planning::LocalView::hnp_status_mutex);
  deepway::pnc::HNPStatusConversion(msg, local_view_.HNP_status.get());
}

void PlanningNode::panel_cmd_callback(
    const std::shared_ptr<geometry_msgs::msg::PoseStamped>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::routing_mutex);
  if (msg->header().frame_id() == "destination") {
    common_msgs::msg::Point2D destination;
    destination.set_x(msg->pose().position().x());
    destination.set_y(msg->pose().position().y());
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  } else if (msg->header().frame_id() == "lane_change") {
    // TODO(liuzhenhuan):temp function
    std::unique_lock<std::shared_mutex> lock_hnp_status(
        deepway::planning::LocalView::lane_change_by_panel_mutex);
    local_view_.lane_change_by_paddle->lane_change_trigger = true;
    local_view_.lane_change_by_paddle->lane_change_command_from_panel =
        static_cast<int>(msg->pose().position().x());
  }
}

void PlanningNode::routing_callback(const std::shared_ptr<routing_msgs::msg::RoutingInfo>& msg) {
  ADEBUG << "Receive routing message...";
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::routing_mutex);
  HeaderConversion(msg->common_header(), local_view_.routing->mutable_header());
  if (msg->e_mercator_x() != 0 || msg->e_mercator_y() != 0) {
    common_msgs::msg::Point2D destination;
    destination.set_x(msg->e_mercator_x());
    destination.set_y(msg->e_mercator_y());
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  }
  if (msg->mercator_x() != 0 || msg->mercator_y() != 0) {
    common_msgs::msg::Point2D change_point;
    change_point.set_x(msg->mercator_x());
    change_point.set_y(msg->mercator_y());
    deepway::pnc::Point2DConversion(
        change_point, local_view_.routing->mutable_change_point());
  }
  local_view_.routing->set_direction(
      static_cast<deepway::pnc::Routing::DirectionType>(msg->direction()));
  local_view_.routing->mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  local_view_.routing->mutable_link_ids()->Clear();
  for (const auto& link_id : msg->link_ids()) {
    local_view_.routing->add_link_ids(std::to_string(link_id));
  }
  local_view_.routing->mutable_lane_ids()->Clear();
  for (const auto& lane_id : msg->lane_ids()) {
    local_view_.routing->add_lane_ids(std::to_string(lane_id));
  }
  // ADEBUG << "Receive routing message: "
  //        << local_view_.routing->ShortDebugString();
}

void PlanningNode::traffic_lights_callback(
    const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::traffic_lights_mutex);
  deepway::pnc::TrafficLightsConversion(msg, local_view_.traffic_lights.get());
  // ADEBUG << "Receive traffic light message: "
  //        << local_view_.traffic_lights->ShortDebugString();
}

void PlanningNode::toll_access_callback(
    const std::shared_ptr<perception_nn_msgs::msg::TollAccess>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::toll_access_mutex);
  deepway::pnc::TollAccessConversion(msg, local_view_.toll_access.get());
  // ADEBUG << "Receive toll access message: "
  //        << local_view_.toll_access->ShortDebugString();
}

void PlanningNode::occ_callback(
   const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::planning::LocalView::occ_obstacles_mutex);
  deepway::pnc::EmOccObstaclesConversion(msg, local_view_.occ_obstacles.get());
}

void PlanningNode::PublishReferenceLins() {
  static uint32_t sequence_num = 0;
  auto reference_lines = std::make_shared<planning_msgs::msg::ReferenceLines>();
  reference_lines->mutable_common_header()->set_timestamp_sec(deepway::pnc::Time::NowInSeconds());
  reference_lines->mutable_common_header()->set_module_name("planning");
  reference_lines->mutable_common_header()->set_sequence_num(sequence_num++);
  auto reflines = deepway::planning::DataPool::Instance()->reference_lines();
  for (auto iter = reflines.begin(); iter != reflines.end(); iter++) {
    planning_msgs::msg::ReferenceLine* reference_line = reference_lines->add_reference_lines();
    reference_line->set_id(std::stoi(iter->id()));
    if (iter->platoon_property().type == 
          deepway::planning::PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
        iter->platoon_property().type == 
          deepway::planning::PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH) {
      reference_line->set_type(planning_msgs::msg::ReferenceLine::LEAD_VEHICLE);
      if (deepway::planning::LeadVehicle::Instance()->is_valided() &&
          deepway::planning::LeadVehicle::Instance()->is_lane_change()) {
        if (deepway::planning::LeadVehicle::Instance()->lane_change_direction() ==
            deepway::pnc::TurnSignal::TURN_LEFT) {
          reference_line->set_turn_signal(common_msgs::msg::VehicleSignal::TURN_LEFT);
          reference_line->mutable_turn_point()->set_x(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().x());
          reference_line->mutable_turn_point()->set_y(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().y());
          reference_line->set_turn_theta(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().theta());
          AERROR << "TurnSignal::TURN_LEFT";
        } else if (deepway::planning::LeadVehicle::Instance()->lane_change_direction() ==
                   deepway::pnc::TurnSignal::TURN_RIGHT) {
          reference_line->set_turn_signal(common_msgs::msg::VehicleSignal::TURN_RIGHT);
          reference_line->mutable_turn_point()->set_x(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().x());
          reference_line->mutable_turn_point()->set_y(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().y());
          reference_line->set_turn_theta(deepway::planning::LeadVehicle::Instance()->lane_change_start_point().theta());
          AERROR << "TurnSignal::TURN_RIGHT";
        } else {
          reference_line->set_turn_signal(common_msgs::msg::VehicleSignal::TURN_NONE);
          AERROR << "TurnSignal::TURN_NONE";
        }
      }
    } else if (iter->platoon_property().type ==
               deepway::planning::PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH) {
      reference_line->set_type(planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE);
    } else {
      reference_line->set_type(planning_msgs::msg::ReferenceLine::LANE);
    }

    const auto& ref_points = iter->reference_points();
    if (ref_points.empty()) {
      reference_line->set_length(0.0);
    } else {
      reference_line->set_length(ref_points.back().s() - ref_points.front().s());
    }
    
    for (int i = 0; i < ref_points.size(); i++) {
      common_msgs::msg::Point2D* point = reference_line->add_reference_points();
      point->set_x(ref_points[i].x());
      point->set_y(ref_points[i].y());
      //reference_line.reference_points.emplace_back(point);
    }

    CalculateOverlapPoints(*iter, reference_line);
    //reference_lines.reference_lines.emplace_back(std::move(reference_line));
  }

  AINFO << "REF_LINE_PUBLISH seq="
        << reference_lines->common_header().sequence_num()
        << " timestamp=" << std::setprecision(17)
        << reference_lines->common_header().timestamp_sec()
        << " lines=" << reference_lines->reference_lines_size()
        << " pool_lines=" << reflines.size();
  for (const auto& line : reference_lines->reference_lines()) {
    AINFO << "REF_LINE_PUBLISH_LINE seq="
          << reference_lines->common_header().sequence_num()
          << " id=" << line.id() << " type=" << line.type()
          << " points=" << line.reference_points_size()
          << " overlap_points=" << line.overlape_points_size();
  }
  pub_ref_lines_->Publish(reference_lines);
  deepway::planning::DataPool::Instance()->clear();
}

// void PlanningNode::PublishOccCluster() {
//   planning_msgs::msg::OccCluster occ_cluster;
//   auto& occ_boxes = deepway::planning::DataPool::Instance()->occ_boxes();
//   for (const auto& occ_box : occ_boxes) {
//     planning_msgs::msg::Box box;
//     box.id = occ_box.id;
//     box.x = occ_box.center[0];
//     box.y = occ_box.center[1];
//     box.theta = occ_box.heading;
//     box.length = occ_box.half_u * 2.0;
//     box.width = occ_box.half_v * 2.0;

//     occ_cluster.boxes.push_back(box);
//   }
//   pub_occ_cluster_->publish(occ_cluster);
// }

void PlanningNode::CalculateOverlapPoints(
    const deepway::planning::ReferenceLine& reference_line,
    planning_msgs::msg::ReferenceLine* const ref_line) {
  if (!ref_line) {
    return;
  }

  std::string id = reference_line.id();
  std::vector<double> overlaps = 
      deepway::planning::RoadTopologyHelper::Instance()->OverlapInfoRange(id);
  
  if (overlaps.empty()) {
    return;
  }

  for (const auto s : overlaps) {
    deepway::pnc::PathPoint point = reference_line.GetReferencePoint(s);
    common_msgs::msg::Point2D* pt = ref_line->add_overlape_points();
    pt->set_x(point.x());
    pt->set_y(point.y());
    //ref_line->overlape_points.emplace_back(std::move(pt));
  }
}

void PlanningNode::GetDestinationFromConfigs() {
  if (deepway::planning::FLAGS_enable_destination_configs) {
    common_msgs::msg::Point2D destination;
    destination.set_x(deepway::planning::FLAGS_destination_x);
    destination.set_y(deepway::planning::FLAGS_destination_y);
    deepway::pnc::Point2DConversion(destination,
                                    local_view_.routing->mutable_destination());
    local_view_.routing->set_valid(true);
  }
}

int PlanningNode::Run() {
  const uint64_t now_sim_time_ns =
      static_cast<uint64_t>(deepway::pnc::Time::NowInNanoSeconds());
  if (now_sim_time_ns == last_run_sim_time_ns_) {
    return 0;
  }
  last_run_sim_time_ns_ = now_sim_time_ns;

  ADEBUG << "======================================================";
  GetDestinationFromConfigs();
  deepway::planning::ADCTrajectory trajectory_pb;
  trajectory_pb.mutable_header()->set_version(VERSION);
  planning_.Process(local_view_, &trajectory_pb);
  auto planning_msg = std::make_shared<planning_msgs::msg::Planning>();
  deepway::pnc::PlanningConversion(trajectory_pb, planning_msg.get());
  pub_planning_->Publish(planning_msg);
  PublishReferenceLins();
  // PublishOccCluster();

  // TODO(liuzhenhuan):Temp lane_change_trigger function
  if (lane_change_by_paddle_flag_) {
    local_view_.lane_change_by_paddle->lane_change_trigger = false;
    lane_change_by_paddle_flag_ = false;
  }
  if (local_view_.lane_change_by_paddle->lane_change_trigger) {
    lane_change_by_paddle_flag_ = true;
  }

  ADEBUG << std::fixed << "traj_timestamp: "
         << deepway::pnc::Time::NowInDateWithSec(
                planning_msg->common_header().timestamp_sec());
  return 0;
}

APOLLO_REGISTER_COMPONENT(PlanningNode)
