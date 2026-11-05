/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/pavaro/safety_guardian_node.h"

#include <cmath>
#include <chrono>
#include <cstdlib>
#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
#include <filesystem>
#endif
#include <functional>
#include <iomanip>
#include <string>
#include <utility>

#include <unistd.h>

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
#include "common/debug/debug_frame_builder.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#endif
#include "common/config/safety_guardian_config_loader.h"
#include "common/gflags/global_gflags.h"
#include "common/input/debug_lead_offset.h"
#include "common/logger.h"
#include "common/interface/ros/slave_topic.h"
#include "common/interface/ros/safety_close_topic.h"
#include "common/time/time.h"
#include "virtual_scene/virtual_scene_engine.h"
#include "virtual_scene/virtual_scene_offset.h"
#include "virtual_scene/virtual_scene_publish.h"
#include "pavaro/lib/module_loader.h"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

namespace {

deepway::safety_guardian::VirtualSceneTrigger::Type ToVirtualSceneTrigger(
    deepway::safety_guardian::VirtualSceneRuntimeConfig::Trigger trigger) {
  using Trigger = deepway::safety_guardian::VirtualSceneRuntimeConfig::Trigger;
  switch (trigger) {
    case Trigger::ON_TIME:
      return deepway::safety_guardian::VirtualSceneTrigger::ON_TIME;
    case Trigger::HAZARD_RISING:
    default:
      return deepway::safety_guardian::VirtualSceneTrigger::HAZARD_RISING;
  }
}

const char* VirtualSceneTriggerName(
    deepway::safety_guardian::VirtualSceneRuntimeConfig::Trigger trigger) {
  using Trigger = deepway::safety_guardian::VirtualSceneRuntimeConfig::Trigger;
  switch (trigger) {
    case Trigger::ON_TIME:
      return "ON_TIME";
    case Trigger::HAZARD_RISING:
    default:
      return "HAZARD_RISING";
  }
}

void LogSgControl(const deepway::safety_guardian::Frame& frame,
                  const deepway::safety_guardian::GuardianOutput& output) {
  const auto& t =
      frame.safety_codriver_model().trajectory_tracking_control;
  AINFO << "SG_CONTROL"
        << " seq=" << frame.sequence_num()
        << " timestamp_sec=" << t.timestamp_sec
        << " evaluated=" << t.evaluated
        << " tracking_valid=" << t.tracking_valid
        << " trajectory_id=" << t.trajectory_id
        << " speed_mps=" << t.speed_mps
        << " yaw_rate_radps=" << t.yaw_rate_radps
        << " measured_steer_deg=" << t.measured_steer_deg
        << " cross_track_error_m=" << t.cross_track_error_m
        << " heading_error_deg=" << t.heading_error_deg
        << " preview_heading_error_deg=" << t.preview_heading_error_deg
        << " heading_error_combine_deg=" << t.heading_error_combine_deg
        << " preview_time_sec=" << t.preview_time_sec
        << " lat_err_k=" << t.lat_err_k
        << " heading_err_gain=" << t.heading_err_gain
        << " target_curvature=" << t.target_curvature
        << " curvature_feedforward_preview_time_sec="
        << t.curvature_feedforward_preview_time_sec
        << " curvature_feedforward_kappa=" << t.curvature_feedforward_kappa
        << " curvature_feedforward_wheelbase_m="
        << t.curvature_feedforward_wheelbase_m
        << " lateral_integral_deg=" << t.lateral_integral_deg
        << " feedforward_steering_deg=" << t.feedforward_steering_deg
        << " curvature_feedforward_steering_deg="
        << t.curvature_feedforward_steering_deg
        << " feedback_steering_deg=" << t.feedback_steering_deg
        << " stanley_steering_deg=" << t.stanley_steering_deg
        << " yaw_rate_error=" << t.yaw_rate_error
        << " yaw_rate_feedback_deg=" << t.yaw_rate_feedback_deg
        << " steer_d_term_deg=" << t.steer_d_term_deg
        << " steering_offset_deg=" << t.steering_offset_deg
        << " requested_steering_deg=" << t.requested_steering_deg
        << " rate_limit_origin_deg=" << t.rate_limit_origin_deg
        << " limited_steering_deg=" << t.limited_steering_deg
        << " steering_rate_degps=" << t.steering_rate_degps
        << " steering_clamped=" << t.steering_clamped
        << " steering_rate_clamped=" << t.steering_rate_clamped
        << " stop_flg=" << t.stop_flg
        << " activation_seeded=" << t.activation_seeded
        << " action_steering=" << output.steering
        << " action_steering_rate=" << output.steering_rate
        << " rejection_reason=\"" << t.rejection_reason << "\"";
}

}  // namespace

SafetyGuardianNode::SafetyGuardianNode() {}

SafetyGuardianNode::~SafetyGuardianNode() {
  if (timer_id_ > 0) {
    apollo::os::computing::Timer::Instance()->RemoveTask(timer_id_);
    timer_id_ = 0;
  }
}

std::string SafetyGuardianNode::SubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(
      deepway::pnc::SafetyClosePncInputTopic(master_topic), IsSlave());
  if (topic != master_topic) {
    AINFO << "subscribe " << topic << " instead of "
          << master_topic;
  }
  return topic;
}

std::string SafetyGuardianNode::PubTopic(const std::string& master_topic) const {
  const std::string topic = deepway::pnc::SlaveTopic(master_topic, IsSlave());
  if (topic != master_topic) {
    AINFO << "slave board, publish " << topic << " instead of " << master_topic;
  }
  return topic;
}

bool SafetyGuardianNode::Init(const std::string& mode) {
  (void)mode;

  if (const char* value = std::getenv("SAFETY_CLOSE_INJECT_GUARDIAN_BRAKE")) {
    inject_guardian_brake_ = true;
    injected_decelerate_ = std::atof(value);
  }
  if (const char* value = std::getenv("SAFETY_CLOSE_INJECT_GUARDIAN_STEER")) {
    inject_guardian_steer_ = true;
    injected_steering_deg_ = std::atof(value);
  }
  if (const char* value = std::getenv("SAFETY_CLOSE_INJECT_START_SEC")) injection_start_sec_ = std::atof(value);
  if (const char* value = std::getenv("SAFETY_CLOSE_INJECT_END_SEC")) injection_end_sec_ = std::atof(value);

  LoadConfig();

  if (!guardian_.Init(config_file_path_)) {
    AERROR << "SafetyGuardian init failed.";
    return false;
  }
  const auto* sg_config = guardian_.config();
  if (sg_config != nullptr) {
    const bool spawn_enabled = sg_config->virtual_scene.enabled;
    const bool offset_enabled = sg_config->virtual_scene.offset.enabled;
    if (spawn_enabled) {
      deepway::safety_guardian::VirtualSceneLibrary library;
      std::string error;
      if (!deepway::safety_guardian::LoadVirtualSceneLibrary(
              config_file_path_, sg_config->virtual_scene.library_file,
              &library, &error)) {
        AERROR << error;
        return false;
      }
      if (!virtual_scene_engine_.Init(
              library, sg_config->virtual_scene.active_scenario_id,
              ToVirtualSceneTrigger(sg_config->virtual_scene.trigger),
              sg_config->virtual_scene.on_time_delay_sec, &error)) {
        AERROR << error;
        return false;
      }
      virtual_scene_spawn_enabled_ = true;
      AINFO << "virtual scene spawn enabled id="
            << sg_config->virtual_scene.active_scenario_id
            << " trigger="
            << VirtualSceneTriggerName(sg_config->virtual_scene.trigger)
            << " on_time_delay_sec="
            << sg_config->virtual_scene.on_time_delay_sec
            << " library=" << sg_config->virtual_scene.library_file;
    }
    if (offset_enabled) {
      virtual_scene_offset_enabled_ = true;
      AINFO << "virtual scene offset enabled x=["
            << sg_config->virtual_scene.roi_offset.x_min << ","
            << sg_config->virtual_scene.roi_offset.x_max << "] y=["
            << sg_config->virtual_scene.roi_offset.y_min << ","
            << sg_config->virtual_scene.roi_offset.y_max << "] y_offset="
            << sg_config->virtual_scene.offset.y_offset;
    }
    virtual_scene_enabled_ = spawn_enabled || offset_enabled;
    debug_lead_offset_enabled_ =
        sg_config->world_model.debug_lead_backward_offset_enabled;
    if (debug_lead_offset_enabled_) {
      AWARN << "debug lead backward offset enabled offset_m="
            << sg_config->world_model.debug_lead_backward_offset_m;
    }
  }

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  EnsureDebugFrameJsonlOpen();
#endif

  // Create subscribers
  sub_prediction_ =
      _node->CreateSubscriber<perception_em_msgs::msg::PredictionObstacles>(
          SubTopic("/perception/em/prediction"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::PredictionObstacles>& msg) {
            this->prediction_callback(msg);
          });

  sub_lead_vehicles_ =
      _node->CreateSubscriber<perception_em_msgs::msg::PredictionLeadVehicles>(
          SubTopic("/perception/em/predictionleadervehicle"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::PredictionLeadVehicles>& msg) {
            this->lead_vehicles_callback(msg);
          });

  sub_trailer_detection_ =
      _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
          SubTopic("/perception/em/inner/lidar_trailer_detection"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::TrailerDetection>& msg) {
            this->trailer_detection_callback(msg);
          });

  sub_localization_ =
      _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
          SubTopic("/localization/output"),
          [this](const std::shared_ptr<
                  localization_msgs::msg::LocalizeOutput>& msg) {
            this->localization_callback(msg);
          });

  sub_chassis_ =
      _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
          SubTopic("/data_interface/chassis/chassis_info"),
          [this](const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
            this->chassis_callback(msg);
          });

  sub_vehicle_body_ =
      _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
          SubTopic("/data_interface/chassis/vehicle_body"),
          [this](const std::shared_ptr<
                  chassis_msgs::msg::VehicleBodyInfo>& msg) {
            this->vehicle_body_callback(msg);
          });

  sub_v2v_vehicle_body_ =
      _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
          SubTopic("/v2v/data_interface/chassis/vehicle_body"),
          [this](const std::shared_ptr<
                  chassis_msgs::msg::VehicleBodyInfo>& msg) {
            this->v2v_vehicle_body_callback(msg);
          });

  sub_planning_ =
      _node->CreateSubscriber<planning_msgs::msg::Planning>(
          SubTopic("/pnc/planning"),
          [this](const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
            this->planning_callback(msg);
          });

  sub_em_lanes_ =
      _node->CreateSubscriber<perception_em_msgs::msg::EmLanes>(
          SubTopic("/perception/em/lanes"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::EmLanes>& msg) {
            this->em_lanes_callback(msg);
          });

  sub_reference_lines_ =
      _node->CreateSubscriber<planning_msgs::msg::ReferenceLines>(
          SubTopic("/pnc/ref_lines"),
          [this](const std::shared_ptr<
                  planning_msgs::msg::ReferenceLines>& msg) {
            this->reference_lines_callback(msg);
          });

  sub_control_ =
      _node->CreateSubscriber<control_msgs::msg::Control>(
          SubTopic("/pnc/control"),
          [this](const std::shared_ptr<control_msgs::msg::Control>& msg) {
            this->control_callback(msg);
          });

  sub_occ_obstacles_ =
      _node->CreateSubscriber<perception_em_msgs::msg::OccObstacles>(
          SubTopic("/perception/em/occ_polygons"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::OccObstacles>& msg) {
            this->occ_obstacles_callback(msg);
          });

  sub_map_mark_info_ =
      _node->CreateSubscriber<map_info_msgs::msg::MapMarkInfo>(
          SubTopic("/map_mark_info"),
          [this](const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg) {
            this->map_mark_info_callback(msg);
          });

  // Probe-only: dump HMI towing / vehicle_length for trailer source audit.
  sub_hmi_vehicle_config_ =
      _node->CreateSubscriber<hmi_msgs::msg::HmiVehicleConfig>(
          SubTopic("/hmi/vehicle_config"),
          [this](const std::shared_ptr<hmi_msgs::msg::HmiVehicleConfig>& msg) {
            this->hmi_vehicle_config_callback(msg);
          });

  // Virtual obstacles from another publisher (e.g. a replayed vehicle bag).
  // Same topic as our own output, so set the tag before subscribing.
  virtual_scene_publisher_tag_ =
      "virtual_scene@" + std::to_string(getpid()) + "_" +
      std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count());
  sub_virtual_prediction_ =
      _node->CreateSubscriber<perception_em_msgs::msg::PredictionObstacles>(
          PubTopic("/pnc/safety/virtual_scene/prediction"),
          [this](const std::shared_ptr<
                  perception_em_msgs::msg::PredictionObstacles>& msg) {
            this->virtual_prediction_callback(msg);
          });

  // Create publisher
  pub_safety_guardian_ =
      _node->CreatePublisher<safety_guardian_msgs::msg::SafetyGuardian>(
          PubTopic("/pnc/safety_guardian"));
  if (virtual_scene_enabled_ || debug_lead_offset_enabled_) {
    pub_virtual_prediction_ =
        _node->CreatePublisher<perception_em_msgs::msg::PredictionObstacles>(
            PubTopic("/pnc/safety/virtual_scene/prediction"));
  }

  // Create 10Hz timer (100ms cycle)
  auto timer_task = apollo::os::computing::Timer::Instance()->AddTask(
      [this] { this->Run(); }, _node, std::chrono::milliseconds(100));
  if (timer_task != nullptr) {
    timer_task->set_name("safety_guardian_run");
    timer_id_ = timer_task->id();
  }

  AINFO << "SafetyGuardianNode created!";
  return true;
}

void SafetyGuardianNode::LoadConfig() {
  std::string config_base = _node->config();
  config_file_path_ = config_base + "safety_guardian/safety_guardian.conf";
  FLAGS_truck_config_file = config_base + "common/truck_config.pb.txt";
#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  const char* pavaro_home = std::getenv("PAVARO_HOME_DIR");
  const std::string log_dir =
      (pavaro_home != nullptr && pavaro_home[0] != '\0')
          ? std::string(pavaro_home) + "/log"
          : "output/acu-linux-x86_64/debug/pnc/log";
  debug_frame_jsonl_path_ =
      log_dir + "/safety_guardian_logsim_debug_frame.jsonl";
#endif

  // Enable simulation time so that Time::NowInSeconds() returns ebag
  // timestamps instead of wall-clock time.  Without this the guardian's
  // input-freshness checks compare wall-clock "now" against sim-time
  // message stamps and every input is considered stale (timed-out).
  FLAGS_use_sim_time = true;
}

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
void SafetyGuardianNode::EnsureDebugFrameJsonlOpen() {
  if (debug_frame_jsonl_.is_open() || debug_frame_jsonl_path_.empty()) {
    return;
  }
  std::error_code error;
  const auto parent =
      std::filesystem::path(debug_frame_jsonl_path_).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, error);
  }
  debug_frame_jsonl_.open(debug_frame_jsonl_path_,
                          std::ios::out | std::ios::trunc);
  if (!debug_frame_jsonl_.is_open()) {
    AERROR << "failed to open debug frame jsonl: " << debug_frame_jsonl_path_;
  } else {
    AINFO << "write debug frame jsonl: " << debug_frame_jsonl_path_;
  }
}
#endif

void SafetyGuardianNode::MarkReceived(
    deepway::safety_guardian::TopicState* topic, double message_time_sec) {
  if (topic == nullptr) {
    return;
  }
  topic->received = true;
  topic->last_receive_time_sec =
      (std::isfinite(message_time_sec) && message_time_sec > 0.0)
          ? message_time_sec
          : deepway::pnc::Time::NowInSeconds();
}

// --- Subscriber callbacks ---

void SafetyGuardianNode::prediction_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
  deepway::pnc::PredictionObstacles snapshot;
  deepway::pnc::PredictionConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.prediction_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.prediction,
               input_snapshot_.prediction_snapshot.header().timestamp_sec());
}

void SafetyGuardianNode::lead_vehicles_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>&
        msg) {
  deepway::pnc::LeadVehicles snapshot;
  deepway::pnc::LeadVehiclesConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.lead_vehicles_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.lead_vehicles,
               input_snapshot_.lead_vehicles_snapshot.header().timestamp_sec());
}

void SafetyGuardianNode::trailer_detection_callback(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg) {
  deepway::pnc::TrailerDetection snapshot;
  deepway::pnc::TrailerDetectionConversion(msg, &snapshot);
  const double timestamp_sec = snapshot.header().timestamp_sec();
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.trailer_detection_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.trailer_detection, timestamp_sec);
}

void SafetyGuardianNode::localization_callback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
  deepway::pnc::Localization snapshot;
  deepway::pnc::LocalizationConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.localization_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.localization,
               input_snapshot_.localization_snapshot.header().timestamp_sec());
}

void SafetyGuardianNode::chassis_callback(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
  deepway::pnc::ChassisInfo snapshot;
  deepway::pnc::BrakeInfoConversion(msg, snapshot.mutable_brake_info());
  deepway::pnc::SteerInfoConversion(msg, snapshot.mutable_steer_info());
  deepway::pnc::VehicleSpeedInfoConversion(
      msg, snapshot.mutable_vehicle_speed_info());
  deepway::pnc::GearBoxInfoConversion(msg, snapshot.mutable_gear_info());
  deepway::pnc::WheelSpeedInfoConversion(msg,
                                          snapshot.mutable_wheel_speed_info());
  const double timestamp_sec = msg->common_header().timestamp_sec();
  std::lock_guard<std::mutex> lock(input_mutex_);
  if (input_snapshot_.chassis_snapshot.has_vehicle_body_info()) {
    *snapshot.mutable_vehicle_body_info() =
        input_snapshot_.chassis_snapshot.vehicle_body_info();
  }
  input_snapshot_.chassis_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.chassis, timestamp_sec);
}

void SafetyGuardianNode::vehicle_body_callback(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  deepway::pnc::VehicleBodyInfo vehicle_body_info;
  deepway::pnc::VehicleBodyInfoConversion(msg, &vehicle_body_info);
  std::lock_guard<std::mutex> lock(input_mutex_);
  *input_snapshot_.chassis_snapshot.mutable_vehicle_body_info() =
      std::move(vehicle_body_info);
}

void SafetyGuardianNode::v2v_vehicle_body_callback(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg) {
  deepway::pnc::VehicleBodyInfo vehicle_body_info;
  deepway::pnc::VehicleBodyInfoConversion(msg, &vehicle_body_info);
  const double timestamp_sec = msg->common_header().timestamp_sec();
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.v2v_vehicle_body_snapshot = std::move(vehicle_body_info);
  MarkReceived(&input_snapshot_.v2v_vehicle_body, timestamp_sec);
}

void SafetyGuardianNode::planning_callback(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  deepway::safety_guardian::PlanningSnapshot snapshot;
  deepway::safety_guardian::PlanningConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.planning_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.planning,
               input_snapshot_.planning_snapshot.timestamp_sec);
}

void SafetyGuardianNode::em_lanes_callback(
    const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg) {
  deepway::pnc::EmLanes snapshot;
  deepway::pnc::EmLanesConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.em_lane_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.em_lanes,
               input_snapshot_.em_lane_snapshot.header().timestamp_sec());
}

void SafetyGuardianNode::reference_lines_callback(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg) {
  deepway::safety_guardian::LaneSnapshot snapshot;
  deepway::safety_guardian::ReferenceLinesConversion(msg, &snapshot);
  if (msg != nullptr) {
    AINFO << "REF_LINE_RECEIVE seq=" << msg->common_header().sequence_num()
          << " timestamp=" << std::setprecision(17)
          << msg->common_header().timestamp_sec()
          << " module=" << msg->common_header().module_name()
          << " raw_lines=" << msg->reference_lines_size()
          << " converted_lines=" << snapshot.lines.size();
  }
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.reference_line_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.reference_lines,
               input_snapshot_.reference_line_snapshot.timestamp_sec);
}

void SafetyGuardianNode::control_callback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  deepway::safety_guardian::ControlSnapshot snapshot;
  deepway::safety_guardian::ControlConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.control_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.control,
               input_snapshot_.control_snapshot.timestamp_sec);
}

void SafetyGuardianNode::occ_obstacles_callback(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg) {
  deepway::pnc::EmOccObstacles snapshot;
  deepway::pnc::EmOccObstaclesConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.occ_obstacle_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.occ_obstacles,
               input_snapshot_.occ_obstacle_snapshot.header().timestamp_sec());
}

void SafetyGuardianNode::map_mark_info_callback(
    const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg) {
  deepway::safety_guardian::MapMarkSnapshot snapshot;
  deepway::safety_guardian::MapMarkInfoConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.map_mark_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.map_mark_info,
               input_snapshot_.map_mark_snapshot.timestamp_sec);
}

void SafetyGuardianNode::hmi_vehicle_config_callback(
    const std::shared_ptr<hmi_msgs::msg::HmiVehicleConfig>& msg) {
  if (msg == nullptr) {
    return;
  }
  deepway::safety_guardian::HmiVehicleConfigSnapshot snapshot;
  snapshot.has_message = true;
  if (msg->has_common_header()) {
    snapshot.timestamp_sec = msg->common_header().timestamp_sec();
  }
  if (msg->has_towing()) {
    snapshot.has_towing = true;
    snapshot.towing = msg->towing();
  }
  if (msg->has_vehicle_length()) {
    snapshot.has_vehicle_length = true;
    snapshot.vehicle_length_m = msg->vehicle_length();
  }
  if (msg->has_weight()) {
    snapshot.has_weight = true;
    snapshot.weight_kg = msg->weight();
  }
  if (msg->has_vehicle_id()) {
    snapshot.vehicle_id = msg->vehicle_id();
  }
  const double timestamp_sec = snapshot.timestamp_sec;
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.hmi_vehicle_config_snapshot = std::move(snapshot);
  MarkReceived(&input_snapshot_.hmi_vehicle_config, timestamp_sec);
}

void SafetyGuardianNode::virtual_prediction_callback(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg) {
  if (msg == nullptr ||
      msg->common_header().module_name() == virtual_scene_publisher_tag_) {
    return;
  }
  deepway::pnc::PredictionObstacles snapshot;
  deepway::pnc::PredictionConversion(msg, &snapshot);
  std::lock_guard<std::mutex> lock(input_mutex_);
  input_snapshot_.subscribed_virtual_prediction_snapshot = std::move(snapshot);
}

void SafetyGuardianNode::TickVirtualScene(
    deepway::safety_guardian::InputSnapshot* snapshot,
    const deepway::pnc::LeadVehicle* debug_lead) {
  if ((!virtual_scene_enabled_ && debug_lead == nullptr) ||
      snapshot == nullptr) {
    return;
  }
  snapshot->virtual_prediction_snapshot.Clear();
  snapshot->virtual_prediction_measurement_times.clear();
  snapshot->has_virtual_prediction = false;
  deepway::safety_guardian::VirtualSceneEgoInput ego;
  const auto& loc = snapshot->localization_snapshot;
  ego.loc_valid = snapshot->localization.received && loc.has_position();
  ego.timestamp_sec = loc.header().timestamp_sec();
  if (!(ego.timestamp_sec > 0.0)) {
    ego.timestamp_sec = deepway::pnc::Time::NowInSeconds();
  }
  ego.world_x = loc.position().x();
  ego.world_y = loc.position().y();
  ego.world_heading = loc.has_eular_angles() ? loc.eular_angles().x()
                                             : loc.heading();
  if (snapshot->chassis_snapshot.has_vehicle_speed_info() &&
      snapshot->chassis_snapshot.vehicle_speed_info().isvalid()) {
    ego.speed_mps = snapshot->chassis_snapshot.vehicle_speed_info().speed();
  } else {
    ego.speed_mps = loc.linear_velocity().x();
  }
  if (snapshot->chassis_snapshot.has_vehicle_body_info()) {
    ego.hazard_on = snapshot->chassis_snapshot.vehicle_body_info()
                        .emergency_light_signal();
  }
  if (virtual_scene_spawn_enabled_) {
    const auto tick = virtual_scene_engine_.Tick(ego);
    snapshot->virtual_prediction_snapshot = tick.prediction;
    for (const auto& obstacle : tick.prediction.prediction_obstacle()) {
      snapshot->virtual_prediction_measurement_times[
          obstacle.perception_obstacle().id()] = tick.prediction.header().timestamp_sec();
    }
  }
  if (virtual_scene_offset_enabled_ && guardian_.config() != nullptr) {
    const int before =
        snapshot->virtual_prediction_snapshot.prediction_obstacle_size();
    deepway::safety_guardian::AppendLateralOffsetObstacles(
        guardian_.config()->virtual_scene, ego,
        snapshot->prediction_snapshot,
        &snapshot->virtual_prediction_snapshot,
        &snapshot->virtual_prediction_measurement_times);
    if (virtual_scene_seq_ % 20 == 0) {
      AINFO << "virtual scene offset copies="
            << (snapshot->virtual_prediction_snapshot.prediction_obstacle_size() -
                before)
            << " input="
            << snapshot->prediction_snapshot.prediction_obstacle_size();
    }
  }
  snapshot->has_virtual_prediction =
      snapshot->virtual_prediction_snapshot.prediction_obstacle_size() > 0;

  ++virtual_scene_seq_;
  if (pub_virtual_prediction_ != nullptr) {
    auto msg =
        std::make_shared<perception_em_msgs::msg::PredictionObstacles>();
    deepway::safety_guardian::VirtualSceneTick publish_tick;
    publish_tick.prediction = snapshot->virtual_prediction_snapshot;
    // Published for viewing only; the SG input already holds the shifted lead.
    if (debug_lead != nullptr) {
      deepway::pnc::PredictionObstacle lead_obstacle;
      if (deepway::safety_guardian::BuildDebugLeadPredictionObstacle(
              *debug_lead, &lead_obstacle)) {
        *publish_tick.prediction.add_prediction_obstacle() =
            std::move(lead_obstacle);
      }
    }
    deepway::safety_guardian::FillVirtualPredictionMsg(
        publish_tick, virtual_scene_seq_, msg.get(),
        virtual_scene_publisher_tag_);
    pub_virtual_prediction_->Publish(msg);
  }
}

int SafetyGuardianNode::Run() {
  const uint64_t now_sim_time_ns =
      static_cast<uint64_t>(deepway::pnc::Time::NowInNanoSeconds());
  // last_run starts at 0; sim clock is also 0 until /clock arrives. Do not
  // drop the first real tick just because both are still zero.
  if (has_last_run_sim_time_ && now_sim_time_ns == last_run_sim_time_ns_) {
    return 0;
  }
  has_last_run_sim_time_ = true;
  last_run_sim_time_ns_ = now_sim_time_ns;

  deepway::safety_guardian::InputSnapshot input_snapshot;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    input_snapshot = input_snapshot_;
  }
  input_snapshot.cycle_timestamp_sec =
      static_cast<double>(now_sim_time_ns) * 1.0e-9;

  const deepway::pnc::LeadVehicle* debug_lead = nullptr;
  if (debug_lead_offset_enabled_ && guardian_.config() != nullptr) {
    debug_lead = deepway::safety_guardian::ApplyDebugLeadBackwardOffset(
        guardian_.config()->world_model, &input_snapshot);
  }
  TickVirtualScene(&input_snapshot, debug_lead);
  // After publishing, so subscribed obstacles are never re-published.
  if (deepway::safety_guardian::AppendSubscribedVirtualObstacles(
          input_snapshot.subscribed_virtual_prediction_snapshot,
          &input_snapshot.virtual_prediction_snapshot,
          &input_snapshot.virtual_prediction_measurement_times) > 0) {
    input_snapshot.has_virtual_prediction = true;
  }

  deepway::safety_guardian::GuardianOutput guardian_output;
  const bool process_ok = guardian_.Process(input_snapshot, &guardian_output);
  if (!process_ok) {
    AERROR << "SafetyGuardian process failed.";
  }

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  // Record every processed frame, including HNP-skipped ticks and conversion
  // failures. Waiting on publish would make the log start after HNP takeover.
  EnsureDebugFrameJsonlOpen();
  if (debug_frame_jsonl_.is_open() && guardian_.has_last_frame() &&
      guardian_.config() != nullptr) {
    const auto debug_frame =
        deepway::safety_guardian::BuildSafetyGuardianDebugFrame(
            guardian_.last_frame().sequence_num(), guardian_.last_frame(),
            *guardian_.config(), guardian_output);
    deepway::safety_guardian::WriteDebugFrameJsonl(debug_frame,
                                                   &debug_frame_jsonl_);
    debug_frame_jsonl_.flush();
  }
#endif

  if (!process_ok) {
    return -1;
  }

  auto output_msg = std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
  if (!guardian_.has_last_frame() ||
      !deepway::safety_guardian::SafetyGuardianConversion(
          guardian_.last_frame(), guardian_output, output_msg.get())) {
    AERROR << "Build SafetyGuardian output failed.";
    return -1;
  }
  if (injection_epoch_ns_ == 0 || now_sim_time_ns < last_injection_sim_time_ns_) {
    injection_epoch_ns_ = now_sim_time_ns;
  }
  last_injection_sim_time_ns_ = now_sim_time_ns;
  const double elapsed_sec = static_cast<double>(now_sim_time_ns - injection_epoch_ns_) * 1.0e-9;
  const bool inject_active = elapsed_sec >= injection_start_sec_ &&
      elapsed_sec < injection_end_sec_;
  const bool injection_state_changed = inject_active != injection_was_active_;
  const bool periodic_injection_log =
      now_sim_time_ns - last_injection_log_ns_ >= 1000000000ULL;
  const bool log_injection = injection_state_changed || periodic_injection_log;
  auto* control = output_msg->mutable_control();
  const bool raw_brake = control->emergency_brake_required();
  const bool raw_steer = control->emergency_steering_required();
  const double raw_decelerate = control->decelerate();
  const double raw_steering = control->steering();
  if (log_injection) {
    AINFO << "SafetyGuardian raw brake=" << raw_brake
          << " raw_decelerate=" << raw_decelerate
          << " steer=" << raw_steer
          << " raw_steering=" << raw_steering
          << " injection_active=" << inject_active
          << " inject_brake_value=" << injected_decelerate_
          << " inject_steer_value=" << injected_steering_deg_;
    last_injection_log_ns_ = now_sim_time_ns;
  }
  if (inject_active && inject_guardian_brake_) {
    control->set_emergency_brake_required(true);
    control->set_decelerate(injected_decelerate_);
    control->set_decelerate_isvalid(true);
  }
  if (inject_active && inject_guardian_steer_) {
    control->set_emergency_steering_required(true);
    control->set_steering(injected_steering_deg_);
    control->set_steering_rate(0.0);
    control->set_steering_isvalid(true);
  }
  if (log_injection && inject_active &&
      (inject_guardian_brake_ || inject_guardian_steer_)) {
    AWARN << "SafetyGuardian injected output elapsed=" << elapsed_sec
          << " raw_brake=" << raw_brake
          << " raw_decelerate=" << raw_decelerate
          << " raw_emergency_steer=" << raw_steer
          << " raw_steer=" << raw_steering
          << " brake_overridden=" << inject_guardian_brake_
          << " injected_decelerate=" << injected_decelerate_
          << " steer_overridden=" << inject_guardian_steer_
          << " injected_steer=" << injected_steering_deg_
          << " final_brake=" << control->emergency_brake_required()
          << " final_decelerate=" << control->decelerate()
          << " final_steer=" << control->steering();
  }
  injection_was_active_ = inject_active;
  pub_safety_guardian_->Publish(output_msg);

  if (guardian_.has_last_frame()) {
    LogSgControl(guardian_.last_frame(), guardian_output);
  }

  return 0;
}

APOLLO_REGISTER_COMPONENT(SafetyGuardianNode)
