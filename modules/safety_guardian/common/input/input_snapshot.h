/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_INPUT_SNAPSHOT_H_
#define SAFETY_GUARDIAN_INTERFACES_INPUT_SNAPSHOT_H_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "chassis.pb.h"
#include "em_lane.pb.h"
#include "em_occ_obstacle.pb.h"
#include "lead_vehicle.pb.h"
#include "localization.pb.h"
#include "prediction_obstacle.pb.h"
#include "trailer_detection.pb.h"

namespace deepway {
namespace safety_guardian {

struct TopicState {
  bool received = false;
  double last_receive_time_sec = 0.0;
};

struct PlanningTrajectoryPointSnapshot {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double theta_sub = 0.0;
  bool theta_sub_valid = false;
  double kappa = 0.0;
  double s = 0.0;
  double v = 0.0;
  double a = 0.0;
  double relative_time = 0.0;
};

struct PlanningSnapshot {
  bool has_message = false;
  double timestamp_sec = 0.0;
  // Actual origin of planning's vehicle-frame geometry; publication can be
  // later than the localization used to generate the path.
  pnc::PathPoint source_pose;
  double total_path_length = 0.0;
  double total_path_time = 0.0;
  uint32_t trajectory_type = 0;
  uint32_t platooning_mode = 0;
  uint32_t scenario_type = 0;
  uint32_t stage_type = 0;
  uint32_t ipts_function_mode = 0;
  int32_t lane_id = 0;
  int32_t target_lane_id = 0;
  uint64_t error_code = 0;
  double target_speed_mps = 0.0;
  bool is_replan = false;
  std::string replan_reason;
  std::string follow_vehicle_id;
  double time_headway_sec = 0.0;
  double speed_difference_kph = 0.0;
  double heading_difference_deg = 0.0;
  double front_bumper_distance_m = 0.0;
  bool is_in_same_lane = false;
  bool has_blocking_obstacles = false;
  double distance_to_leader_m = 0.0;
  double leading_vehicle_x = 0.0;
  double leading_vehicle_y = 0.0;
  bool find_valid_leading_vehicle = false;
  bool estop = false;
  bool collision_risk = false;
  // LaneChangeStatus.status: 0=LANE_FOLLOW, 2=LANE_CHANGE_PREPARE, 3=LANE_CHANGE.
  uint32_t lane_change_status = 0;
  // Planning turn_signal / blinker (0=NONE,1=LEFT,2=RIGHT). Rear-fast
  // deviation side uses this as a fallback after chassis body lights.
  uint32_t turn_signal = 0;
  // From ADCTrajectory.trajectory_point only (path_point unused).
  std::vector<PlanningTrajectoryPointSnapshot> trajectory_points;
};

struct LanePointSnapshot {
  double x = 0.0;
  double y = 0.0;
};

struct LaneLineSnapshot {
  std::string id;
  std::string type;
  std::string source;
  std::vector<LanePointSnapshot> points;
};

struct LaneSnapshot {
  bool has_message = false;
  double timestamp_sec = 0.0;
  std::vector<LaneLineSnapshot> lines;
};

// Snapshot of /map_mark_info used for scene recognition.
// Each scene carries the raw enum value from the proto (0=INVALID/APPROACH/
// ON/EXIT) and a signed distance in metres.  The task converts these into
// SceneState / SceneMarkInfo.
struct MapMarkSceneField {
  bool has_field = false;
  uint32_t warning_state = 0;  // raw enum from MapMarkInfo::WarnType
  int32_t distance = 0;        // raw signed distance from the proto
};

struct MapMarkSnapshot {
  bool has_message = false;
  double timestamp_sec = 0.0;
  MapMarkSceneField toll;
  MapMarkSceneField intersection;
  MapMarkSceneField ramp;
  MapMarkSceneField tunnel;
};

struct ControlSnapshot {
  bool has_message = false;
  double timestamp_sec = 0.0;
  double wheel_torque = 0.0;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
  double acceleration = 0.0;
  double speed_mps = 0.0;
  bool wheel_torque_isvalid = false;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  bool standstill_brake = false;
  bool emergency_brake = false;
  bool parking_brake = false;
  double vehicle_mass_kg = 0.0;
  uint32_t error_code = 0;
  double control_cycle_time_ms = 0.0;
  double control_node_cost_time_ms = 0.0;
  double mpc_acceleration = 0.0;
  double mpc_steering = 0.0;
  bool has_mpc_lateral_error = false;
  double mpc_lateral_error_m = 0.0;
  double mpc_longitudinal_error_m = 0.0;
  double mpc_solve_status = 0.0;
  double mpc_iteration_number = 0.0;
  double lateral_real_steer_wheel_angle = 0.0;
  double lateral_steering_offset = 0.0;
};

// Probe-only copy of /hmi/vehicle_config for trailer signal audits. Does not
// drive ego geometry or jointed gates.
struct HmiVehicleConfigSnapshot {
  bool has_message = false;
  double timestamp_sec = 0.0;
  bool has_towing = false;
  uint32_t towing = 0;
  bool has_vehicle_length = false;
  double vehicle_length_m = 0.0;
  bool has_weight = false;
  double weight_kg = 0.0;
  std::string vehicle_id;
};

struct InputSnapshot {
  // Runtime/simulation cycle clock, independent of any upstream publisher.
  // Offline callers may omit it and use their latest received input stamp.
  double cycle_timestamp_sec = 0.0;
  TopicState prediction;
  TopicState lead_vehicles;
  TopicState trailer_detection;
  TopicState localization;
  TopicState chassis;
  // V2V lead vehicle_body (separate from ego chassis vehicle_body).
  TopicState v2v_vehicle_body;
  TopicState planning;
  TopicState control;
  TopicState occ_obstacles;
  TopicState em_lanes;
  TopicState reference_lines;
  TopicState map_mark_info;
  TopicState hmi_vehicle_config;

  pnc::Localization localization_snapshot;
  pnc::ChassisInfo chassis_snapshot;
  // Lead/observer body from /v2v/data_interface/chassis/vehicle_body.
  pnc::VehicleBodyInfo v2v_vehicle_body_snapshot;
  PlanningSnapshot planning_snapshot;
  pnc::EmLanes em_lane_snapshot;
  LaneSnapshot reference_line_snapshot;
  pnc::PredictionObstacles prediction_snapshot;
  pnc::LeadVehicles lead_vehicles_snapshot;
  pnc::TrailerDetection trailer_detection_snapshot;
  ControlSnapshot control_snapshot;
  pnc::EmOccObstacles occ_obstacle_snapshot;
  MapMarkSnapshot map_mark_snapshot;
  HmiVehicleConfigSnapshot hmi_vehicle_config_snapshot;

  bool has_virtual_prediction = false;
  pnc::PredictionObstacles virtual_prediction_snapshot;
  // Mixed batches retain each object's measurement time, independently of
  // the common message header (spawned and offset-copy times may differ).
  std::unordered_map<uint32_t, double> virtual_prediction_measurement_times;
  // Last /pnc/safety/virtual_scene/prediction from another publisher (e.g. a
  // replayed bag); merged into virtual_prediction_snapshot each tick.
  pnc::PredictionObstacles subscribed_virtual_prediction_snapshot;
};

// Geometry normalized once by WorldModelTask. Raw inputs remain available for
// diagnostics and history; consumers must not reapply their source transform.
struct AlignedInputSnapshot {
  bool built = false;
  // All normalized geometry and relative trajectory times use this epoch;
  // each message timestamp remains its original publication time for health.
  double geometry_timestamp_sec = 0.0;
  PlanningSnapshot planning_snapshot;
  pnc::LeadVehicles lead_vehicles_snapshot;
  LaneSnapshot reference_line_snapshot;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_INPUT_SNAPSHOT_H_
