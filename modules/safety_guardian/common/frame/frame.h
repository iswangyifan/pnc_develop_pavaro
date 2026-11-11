/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_RUNTIME_FRAME_H_
#define SAFETY_GUARDIAN_RUNTIME_FRAME_H_

#include <cstdint>

#include "common/debug/collision_event_debug.h"
#include "common/debug/dynamics_monitor_debug.h"
#include "common/debug/trajectory_sanity_debug.h"
#include "common/debug/occ_collision_debug.h"
#include "common/debug/planner_sway_debug.h"
#include "common/debug/prediction_obstacle_collision_debug.h"
#include "common/debug/road_departure_debug.h"
#include "common/debug/task_trace_debug.h"
#include "common/ego/ego_model.h"
#include "common/input/input_health.h"
#include "common/input/input_snapshot.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/safety_codriver/safety_codriver_model.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

class Frame {
 public:
  bool Init(uint64_t sequence_num, double timestamp_sec,
            const InputSnapshot& input_snapshot);

  uint64_t sequence_num() const { return sequence_num_; }
  void set_sequence_num(uint64_t sequence_num) { sequence_num_ = sequence_num; }
  double timestamp_sec() const { return timestamp_sec_; }

  const InputHealth& input_health() const { return input_health_; }
  InputHealth* mutable_input_health() { return &input_health_; }
  const InputSnapshot& input_snapshot() const { return input_snapshot_; }
  const AlignedInputSnapshot& aligned_input_snapshot() const {
    return aligned_input_snapshot_;
  }
  AlignedInputSnapshot* mutable_aligned_input_snapshot() {
    return &aligned_input_snapshot_;
  }
  const PlanningSnapshot& planning_snapshot() const {
    return aligned_input_snapshot_.built
        ? aligned_input_snapshot_.planning_snapshot
        : input_snapshot_.planning_snapshot;
  }
  const pnc::LeadVehicles& lead_vehicles_snapshot() const {
    return aligned_input_snapshot_.built
        ? aligned_input_snapshot_.lead_vehicles_snapshot
        : input_snapshot_.lead_vehicles_snapshot;
  }
  const LaneSnapshot& reference_line_snapshot() const {
    return aligned_input_snapshot_.built
        ? aligned_input_snapshot_.reference_line_snapshot
        : input_snapshot_.reference_line_snapshot;
  }

  const WorldModel& world_model() const { return world_model_; }
  WorldModel* mutable_world_model() { return &world_model_; }

  const EgoModel& ego_model() const { return ego_model_; }
  EgoModel* mutable_ego_model() { return &ego_model_; }

  const PrimaryDriverModel& primary_driver_model() const {
    return primary_driver_model_;
  }
  PrimaryDriverModel* mutable_primary_driver_model() {
    return &primary_driver_model_;
  }

  const SafetyCoDriverModel& safety_codriver_model() const {
    return safety_codriver_model_;
  }
  SafetyCoDriverModel* mutable_safety_codriver_model() {
    return &safety_codriver_model_;
  }

  OccCollisionDebug* mutable_occ_collision_debug() {
    return &occ_collision_debug_;
  }
  const OccCollisionDebug& occ_collision_debug() const {
    return occ_collision_debug_;
  }

  PredictionObstacleCollisionDebug*
  mutable_prediction_obstacle_collision_debug() {
    return &prediction_obstacle_collision_debug_;
  }
  const PredictionObstacleCollisionDebug&
  prediction_obstacle_collision_debug() const {
    return prediction_obstacle_collision_debug_;
  }

  CollisionEventDebugList* mutable_collision_event_debug() {
    return &collision_event_debug_;
  }
  const CollisionEventDebugList& collision_event_debug() const {
    return collision_event_debug_;
  }

  TaskTraceDebugList* mutable_task_trace_debug() { return &task_trace_debug_; }
  const TaskTraceDebugList& task_trace_debug() const { return task_trace_debug_; }

  PlannerSwayDebug* mutable_planner_sway_debug() {
    return &planner_sway_debug_;
  }
  const PlannerSwayDebug& planner_sway_debug() const {
    return planner_sway_debug_;
  }

  RoadDepartureDebug* mutable_road_departure_debug() {
    return &road_departure_debug_;
  }
  const RoadDepartureDebug& road_departure_debug() const {
    return road_departure_debug_;
  }

  DynamicsMonitorDebug* mutable_dynamics_monitor_debug() {
    return &dynamics_monitor_debug_;
  }
  const DynamicsMonitorDebug& dynamics_monitor_debug() const {
    return dynamics_monitor_debug_;
  }

  TrajectorySanityDebug* mutable_trajectory_sanity_debug() {
    return &trajectory_sanity_debug_;
  }
  const TrajectorySanityDebug& trajectory_sanity_debug() const {
    return trajectory_sanity_debug_;
  }

  // Wall-clock of SafetyGuardian::RunOnce from BuildFrame through diagnosis.
  // This is the outer compute duration published as latency_stats.total_time_ms.
  void set_process_time_ms(double process_time_ms) {
    process_time_ms_ = process_time_ms;
  }
  double process_time_ms() const { return process_time_ms_; }

 private:
  uint64_t sequence_num_ = 0;
  double timestamp_sec_ = 0.0;
  InputSnapshot input_snapshot_;
  AlignedInputSnapshot aligned_input_snapshot_;
  InputHealth input_health_;
  WorldModel world_model_;
  EgoModel ego_model_;
  PrimaryDriverModel primary_driver_model_;
  SafetyCoDriverModel safety_codriver_model_;
  OccCollisionDebug occ_collision_debug_;
  PredictionObstacleCollisionDebug prediction_obstacle_collision_debug_;
  CollisionEventDebugList collision_event_debug_;
  TaskTraceDebugList task_trace_debug_;
  PlannerSwayDebug planner_sway_debug_;
  RoadDepartureDebug road_departure_debug_;
  DynamicsMonitorDebug dynamics_monitor_debug_;
  TrajectorySanityDebug trajectory_sanity_debug_;
  double process_time_ms_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_RUNTIME_FRAME_H_
