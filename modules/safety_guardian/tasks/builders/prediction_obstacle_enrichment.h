/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Parameters used when enriching a single obstacle. Defaults match collision /
// region-map geometry so bumper-aware gaps stay consistent with the rest of
// safety_guardian.
struct PredictionObstacleEnrichmentOptions {
  double ego_front_offset_m = 6.521;
  double ego_half_width_m = 1.3;
  // Soft upper bound written into obstacle.ttc_sec / thw_sec when there is no
  // meaningful closing risk (matches WorldModelObstacle field defaults).
  double no_risk_time_sec = 25.0;
  // Only treat an object as longitudinally relevant for TTC/THW when its
  // lateral offset magnitude is below this gate (roughly one lane + margin).
  double longitudinal_risk_lat_gate_m = 4.0;

  // Temporary fixed confidence written onto every enriched obstacle.
  double default_confidence = 80.0;

  // Crossing second gate: lateral closing toward ego, and lateral dominates.
  double crossing_min_lat_closing_mps = 0.5;
  double crossing_lat_over_lon_ratio = 1.0;

  // Cut-in second gate: lateral closing toward ego, same-direction traffic.
  double cut_in_min_lat_closing_mps = 0.3;
  // Obstacle velocity along ego +x (absolute, not relative) must exceed this.
  double cut_in_min_forward_speed_mps = 1.0;

  // When perception acceleration is missing/zero: estimate from velocity.
  // filtered = alpha * raw_dv_dt + (1 - alpha) * filtered_prev
  double accel_filter_alpha = 0.3;
  double accel_estimate_max_dt_sec = 0.5;
  double accel_estimate_min_dt_sec = 1.0e-3;
};

// Cross-frame state for velocity-based acceleration estimation.
struct ObstacleAccelFilterState {
  bool has_prev = false;
  double prev_time_sec = 0.0;
  double prev_vx = 0.0;
  double prev_vy = 0.0;
  double filtered_ax = 0.0;
  double filtered_ay = 0.0;
};

using ObstacleAccelFilterMap =
    std::unordered_map<uint32_t, ObstacleAccelFilterState>;

// Fills geometry, ego-frame kinematics, Frenet (s,l) on the planning path,
// bumper-aware TTC/THW, and EgoRegionMap overlap flags on |obstacle|.
// When acceleration is unavailable, estimates world ax/ay from filtered
// velocity derivatives and writes relative acceleration from that estimate.
void EnrichPredictionObstacle(
    const EgoState& ego, double ego_speed_mps, double timestamp_sec,
    const std::vector<WorldModelTrajectoryPoint>& planning_path,
    const EgoRegionMap* region_map,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* accel_filter, WorldModelObstacle* obstacle);

// Drop filter entries for ids that are no longer present this frame.
void PruneObstacleAccelFilters(const std::vector<WorldModelObstacle>& obstacles,
                               ObstacleAccelFilterMap* filters);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_
