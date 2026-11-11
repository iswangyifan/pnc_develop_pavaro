/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/frame/frame.h"

namespace deepway {
namespace safety_guardian {

bool Frame::Init(uint64_t sequence_num, double timestamp_sec,
                 const InputSnapshot& input_snapshot) {
  sequence_num_ = sequence_num;
  timestamp_sec_ = timestamp_sec;
  input_snapshot_ = input_snapshot;
  aligned_input_snapshot_ = AlignedInputSnapshot{};
  input_health_ = InputHealth{};
  world_model_ = WorldModel{};
  ego_model_ = EgoModel{};
  primary_driver_model_ = PrimaryDriverModel{};
  safety_codriver_model_.ResetForFrame(sequence_num);
  occ_collision_debug_ = OccCollisionDebug{};
  prediction_obstacle_collision_debug_ = PredictionObstacleCollisionDebug{};
  collision_event_debug_ = CollisionEventDebugList{};
  task_trace_debug_ = TaskTraceDebugList{};
  planner_sway_debug_ = PlannerSwayDebug{};
  road_departure_debug_ = RoadDepartureDebug{};
  dynamics_monitor_debug_ = DynamicsMonitorDebug{};
  trajectory_sanity_debug_ = TrajectorySanityDebug{};
  process_time_ms_ = 0.0;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
