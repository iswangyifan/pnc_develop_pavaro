/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_PREDICTION_OBSTACLE_COLLISION_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_PREDICTION_OBSTACLE_COLLISION_DEBUG_H_

#include <cstdint>

namespace deepway {
namespace safety_guardian {

// Per-frame counters / timings for PredictionObstacleCollisionTask.
struct PredictionObstacleCollisionDebug {
  bool evaluated = false;
  // Mirrors config.use_constant_velocity_trajectory for this frame.
  bool use_constant_velocity_trajectory = true;

  uint64_t obstacle_count = 0;
  uint64_t static_obstacle_count = 0;
  uint64_t dynamic_obstacle_count = 0;
  uint64_t skipped_far_ahead_count = 0;
  uint64_t skipped_behind_count = 0;

  // Static obstacles: full path sample query (shared coarse+refine).
  uint64_t static_path_query_count = 0;
  double static_path_ms = 0.0;

  // Dynamic obstacles: future trajectory vs ego samples.
  uint64_t dynamic_future_query_count = 0;
  uint64_t dynamic_horizon_reject_count = 0;
  uint64_t dynamic_horizon_pass_count = 0;
  uint64_t dynamic_window_reject_count = 0;
  uint64_t dynamic_window_pass_count = 0;
  uint64_t dynamic_sample_refine_count = 0;
  uint64_t dynamic_precise_distance_count = 0;
  double dynamic_future_ms = 0.0;

  double total_ms = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_PREDICTION_OBSTACLE_COLLISION_DEBUG_H_
