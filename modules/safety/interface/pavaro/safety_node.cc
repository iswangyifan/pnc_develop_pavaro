/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/pavaro/safety_node.h"

#include <chrono>
#include <iostream>

#include "common/file/file.h"
#include "common/interface/ros/conversion.h"
#include "common/interface/ros/slave_topic.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "interface/pavaro/conversion.h"
#include "pavaro/lib/module_loader.h"
#include "safety_param_config.pb.h"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

SafetyNode::SafetyNode() {}

SafetyNode::~SafetyNode() {
  if (safety_timer_id_ > 0) {
    apollo::os::computing::Timer::Instance()->RemoveTask(safety_timer_id_);
    safety_timer_id_ = 0;
  }
}

std::string SafetyNode::SubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, subscribe " << topic << " instead of "
          << master_topic;
  }
  return topic;
}

std::string SafetyNode::PubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, publish " << topic << " instead of " << master_topic;
  }
  return topic;
}


bool SafetyNode::Init(const std::string& mode) {
  (void) mode;

  LoadConfig();
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);
  deepway::pnc::File::LogGflagConfig(gflag_config_file_path_);

  FLAGS_truck_config_file = truck_config_file_;

  InitLocalView();

  // Create Subscriptions
  // 1. Subscripte prediction
  std::string prediction_topic = SubTopic("/perception/em/prediction");
  sub_prediction_ =
      _node->CreateSubscriber<perception_em_msgs::msg::PredictionObstacles>(
          prediction_topic, [this](const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
              this->prediction_callback(msg);
          });

  // 1. Subscripte prediction
  std::string safety_related_topic = SubTopic("/perception/em/safety_related_obstacles");
  sub_safety_related_obstacles_ =
      _node->CreateSubscriber<perception_em_msgs::msg::EmObstacles>(
          safety_related_topic, [this](const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg) {
              this->safety_related_callback(msg);
          });

  // 2. Subscripte trailer detection
  std::string trailer_detection_topic =
      SubTopic("/perception/em/inner/lidar_trailer_detection");
  sub_trailer_detection_ =
      _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
          trailer_detection_topic, [this](const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
              this->trailer_detection_callback(msg);
          });

  // 2.1 Subscripte trailer detection
  std::string occ_detect_no_spd_topic = SubTopic("/perception/em/inner/occ_polygons");
  sub_occ_detect_no_spd_ =
      _node->CreateSubscriber<perception_em_msgs::msg::OccPolygons>(
          occ_detect_no_spd_topic, [this](const std::shared_ptr<perception_em_msgs::msg::OccPolygons>& msg) {
              this->occ_detect_no_spd_callback(msg);
          });
          
  // 2.2 Subscripte occ_polygons_target  
  std::string occ_obstacles_targets_topic = SubTopic("/perception/em/occ_polygons_target");
  sub_occ_obstacles_targets_ =
      _node->CreateSubscriber<perception_em_msgs::msg::OccObstacles>(
          occ_obstacles_targets_topic, [this](const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
              this->occ_obstacles_targets_callback(msg);
          });

  std::string occ_obstacles_topic = SubTopic("/perception/em/occ_polygons");
  sub_occ_obstacles_ = _node->CreateSubscriber<perception_em_msgs::msg::OccObstacles>(
      occ_obstacles_topic, [this](const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
          this->occ_obstacles_callback(msg);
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

  // 5. Subscripte chassis
  std::string chassis_info_topic = SubTopic("/data_interface/chassis/chassis_info");
  sub_chassis_info_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
      chassis_info_topic, [this](const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
          this->chassis_info_callback(msg);    
      });

  // 6. Subscripte hnp status
  std::string vehicle_body_topic = SubTopic("/data_interface/chassis/vehicle_body");
  sub_vehicle_body_ =
      _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
          vehicle_body_topic, [this](const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
              this->vehicle_body_callback(msg); 
          });

  // 7. Subscripte lead vehicle
  std::string lead_vehicle_topic = SubTopic("/perception/em/predictionleadervehicle");
  sub_lead_vehicles_ = _node->CreateSubscriber<perception_em_msgs::msg::PredictionLeadVehicles>(
      lead_vehicle_topic, [this](const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg) {
          this->lead_vehilces_callback(msg);  
      });

  // 8. Subscribe platoon state
  std::string platoon_state_topic = SubTopic("/psc/state_output");
  sub_platoon_state_ =
      _node->CreateSubscriber<platoon_control_msgs::msg::PlatoonState>(
          platoon_state_topic, [this](const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg) {
              this->platoon_state_callback(msg);
          });

  // 9. Subscribe control
  std::string control_topic = SubTopic("/pnc/control");
  sub_control_ = _node->CreateSubscriber<control_msgs::msg::Control>(
      control_topic, [this](const std::shared_ptr<control_msgs::msg::Control>& msg) {
          this->control_callback(msg);  
      });

  // 10. Subscribe planning
  std::string planning_topic = SubTopic("/pnc/planning");
  sub_planning_ = _node->CreateSubscriber<planning_msgs::msg::Planning>(
      planning_topic, [this](const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
          this->planning_callback(msg);   
      });;

  // 11. Subscribe reference lines
  std::string ref_lines_topic = SubTopic("/pnc/ref_lines");
  sub_reference_lines_ =
      _node->CreateSubscriber<planning_msgs::msg::ReferenceLines>(
          ref_lines_topic, [this](const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg) {
              this->reference_lines_callback(msg);
          });

  // Create Publisher
  std::string safety_topic = PubTopic("/pnc/safety_control");
  pub_safety_ =
      _node->CreatePublisher<safety_msgs::msg::SafetyOutput>(safety_topic);

  int cycle_time =
      static_cast<int>(1.0 / deepway::safety::FLAGS_safety_loop_rate * 1000.0);

  auto timer_task = ::apollo::os::computing::Timer::Instance()->AddTask(
        [this] {this->Run();}, _node, std::chrono::milliseconds(cycle_time));
  if (timer_task != nullptr) {
      timer_task->set_name("run");
      safety_timer_id_ = timer_task->id();
  }

  // Init safety node
  if (!safety_.Init(proto_config_file_path_)) {
    AERROR << "safe node init failed! ";
    return false;
  }
  
  AINFO << "safety Node Created!";
  AINFO << "safety control running on "
        << (IsMaster() ? "MASTER" : (IsSlave() ? "SLAVE" : "UNKNOWN"))
        << " board";

  return true;
}

void SafetyNode::InitLocalView() {
  local_view_.prediction_obstacles =
      std::make_shared<deepway::pnc::PredictionObstacles>();
  local_view_.safety_related_obstacles =
      std::make_shared<deepway::pnc::EmpncObstacles>();
  local_view_.chassis_info = std::make_shared<deepway::pnc::ChassisInfo>();
  local_view_.localization = std::make_shared<deepway::pnc::Localization>();
  local_view_.trailer_detection =
      std::make_shared<deepway::pnc::TrailerDetection>();
  local_view_.occ_detect_no_spd = std::make_shared<deepway::pnc::OccpncDetection>();
  local_view_.occ_obstacles = std::make_shared<deepway::pnc::EmOccObstacles>();
  local_view_.occ_obstacles_targets = std::make_shared<deepway::pnc::EmOccObstacles>();
  local_view_.em_lanes = std::make_shared<deepway::pnc::EmLanes>();
  local_view_.HNP_status = std::make_shared<deepway::pnc::HNPStatus>();
  local_view_.lead_vehicles = std::make_shared<deepway::pnc::LeadVehicles>();
  local_view_.platoon_state = std::make_shared<deepway::pnc::PlatoonState>();
  local_view_.control_command =
      std::make_shared<deepway::control::ControlCommand>();
  local_view_.adc_trajectory =
      std::make_shared<deepway::planning::ADCTrajectory>();
  local_view_.reference_lines =
      std::make_shared<deepway::safety::ReferenceLines>();
}

void SafetyNode::LoadConfig() {
  std::string config_path = _node->config() + "common/safety_param_config.conf";
  ::apollo::os::computing::ModuleLoader module_loader;
  deepway::pnc::SafetyParamConf config;
  bool res = module_loader.ReadConfig(config_path.c_str(), &config);
  if (!res) {
    AERROR << "read pnc safety config error." << config_path;
    return;
  }
  std::string safety_base_path = _node->config();
  proto_config_file_path_ = safety_base_path + config.proto_config_file_path();
  gflag_config_file_path_ = safety_base_path + config.gflag_config_file_path();
  truck_config_file_ = safety_base_path + "common/truck_config.pb.txt";
  FLAGS_use_sim_time = config.use_sim_time();
}

void SafetyNode::prediction_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::prediction_obstacles_mutex);
  deepway::pnc::PredictionConversion(
    msg, local_view_.prediction_obstacles.get());
}

void SafetyNode::safety_related_callback(
    const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::safety_related_obstacles_mutex);
  deepway::pnc::SafetyRelatedObstaclesConversion(
      msg, local_view_.safety_related_obstacles.get());
}

void SafetyNode::lead_vehilces_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::lead_vehicles_mutex);
  deepway::pnc::LeadVehiclesConversion(msg, local_view_.lead_vehicles.get());
  local_view_.lead_vehicle_velocities.clear();
  local_view_.lead_vehicle_velocities.reserve(
      msg->prediction_lead_vehicle_size());
  for (const auto& lead_vehicle : msg->prediction_lead_vehicle()) {
    deepway::pnc::Point3D velocity;
    deepway::pnc::Point3DConversion(
        lead_vehicle.prediction_obstacle().perception_obstacle().velocity(),
        &velocity);
    local_view_.lead_vehicle_velocities.push_back(velocity);
  }
}

void SafetyNode::platoon_state_callback(
    const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::platoon_state_mutex);
  deepway::pnc::PlatoonStateConversion(msg, local_view_.platoon_state.get());
}

void SafetyNode::control_callback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::control_mutex);
  deepway::pnc::ControlConversion(msg, local_view_.control_command.get());
}

void SafetyNode::trailer_detection_callback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::trailer_detection_mutex);
  deepway::pnc::TrailerDetectionConversion(msg,
                                           local_view_.trailer_detection.get());
}

void SafetyNode::occ_detect_no_spd_callback(
    const std::shared_ptr<perception_em_msgs::msg::OccPolygons>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::occ_detect_no_spd_mutex);
  deepway::pnc::OccpncDetectionConversion(msg, local_view_.occ_detect_no_spd.get());
}

void SafetyNode::occ_obstacles_callback(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::occ_obstacles_mutex);
  deepway::pnc::EmOccObstaclesConversion(msg, local_view_.occ_obstacles.get());
}

void SafetyNode::occ_obstacles_targets_callback(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::occ_obstacles_targets_mutex);
  deepway::pnc::EmOccObstaclesConversion(msg, local_view_.occ_obstacles_targets.get());
}

void SafetyNode::emlanes_callback(
    const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::em_lanes_mutex);
  deepway::pnc::EmLanesConversion(msg, local_view_.em_lanes.get());
}

void SafetyNode::localization_callback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  // loc in vehicle coodinate
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::localization_mutex);
  deepway::pnc::LocalizationConversion(msg, local_view_.localization.get());
}

void SafetyNode::chassis_info_callback(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::chassis_info_mutex);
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

void SafetyNode::vehicle_body_callback(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  std::unique_lock<std::shared_mutex> lock_veh_body(
      deepway::safety::LocalView::chassis_info_vehiclebody_mutex);
  deepway::pnc::VehicleBodyInfoConversion(
    msg, local_view_.chassis_info->mutable_vehicle_body_info());
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::hnp_status_mutex);
  deepway::pnc::HNPStatusConversion(msg, local_view_.HNP_status.get());
}

void SafetyNode::planning_callback(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::planning_mutex);
  deepway::pnc::PlanningConversion(msg, local_view_.adc_trajectory.get());
  local_view_.adc_trajectory->clear_path_point();
  for (const auto& path_point : msg->path_point()) {
    deepway::pnc::PathPointConversion(
        path_point, local_view_.adc_trajectory->add_path_point());
  }
  // 
  if (msg->has_lateral_shift_obstacle()) {
    const auto& src = msg->lateral_shift_obstacle();
    auto* dst = local_view_.adc_trajectory->mutable_lateral_shift_status();
    
    if (src.has_id()) {
      dst->set_obstacle_id(src.id());
    }
    if (src.has_direction()) {
      dst->set_type(static_cast<deepway::planning::LateralShiftStatus::Type>(src.direction()));
    }
    if (src.has_distance()) {
      dst->set_distance_m(src.distance());
    }
    
    // AINFO << "Copied lateral_shift_obstacle from planning msg: id=" << src.id()
    //       << ", direction=" << src.direction()
    //       << ", distance=" << src.distance();
  } else {
    local_view_.adc_trajectory->clear_lateral_shift_status();
    AINFO << "lateral_shift_obstacle not present in planning msg";
  }
}

void SafetyNode::reference_lines_callback(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg) {
  std::unique_lock<std::shared_mutex> lock(
      deepway::safety::LocalView::reference_lines_mutex);
  deepway::pnc::ReferenceLinesConversion(
      msg, local_view_.reference_lines.get());
}

int SafetyNode::Run() {
  const uint64_t now_sim_time_ns =
      static_cast<uint64_t>(deepway::pnc::Time::NowInNanoSeconds());
  if (now_sim_time_ns == last_run_sim_time_ns_) {
    return 0;
  }
  last_run_sim_time_ns_ = now_sim_time_ns;

  deepway::pnc::SafetyOutput safe_output_proto;

  safety_.Process(local_view_, &safe_output_proto);

  auto safe_output_msg = std::make_shared<safety_msgs::msg::SafetyOutput>();
  deepway::pnc::SafetyOutputConversion(safe_output_proto, safe_output_msg);
  pub_safety_->Publish(safe_output_msg);
  return 0;
}

APOLLO_REGISTER_COMPONENT(SafetyNode)
