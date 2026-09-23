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
  // Frenet |SL_l| is below this gate (roughly one lane + margin).
  double longitudinal_risk_lat_gate_m = 4.0;

  // Temporary fixed confidence written onto every enriched obstacle.
  double default_confidence = 80.0;

  // Crossing second gate: lateral closing toward ego.
  double crossing_min_lat_closing_mps = 0.5;

  // Cut-in second gate: lateral closing toward ego, same-direction traffic.
  double cut_in_min_lat_closing_mps = 0.3;
  // Obstacle velocity along ego +x (absolute, not relative) must exceed this.
  double cut_in_min_forward_speed_mps = 1.0;

  // When perception acceleration is missing/zero: estimate from velocity.
  // filtered = alpha * raw_dv_dt + (1 - alpha) * filtered_prev
  double accel_filter_alpha = 0.3;
  double accel_estimate_max_dt_sec = 0.5;
  double accel_estimate_min_dt_sec = 1.0e-3;

  // Frenet projection: local window around previous SL_s, with |Δs| validation
  // and full-path fallback when the warm start looks wrong (id jump / cut-across).
  double frenet_local_window_m = 10.0;
  double frenet_max_s_jump_m = 8.0;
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

// Per-obstacle previous Frenet s for local-window projection warm start.
using ObstacleSlWarmStartMap = std::unordered_map<uint32_t, double>;

// Vehicle-frame Frenet reference: ego_history (world→vehicle) stitched to
// ego_predicted_trajectory.path_points. s=0 at current ego (0,0); history is
// negative s, predicted is positive. Near-duplicate stitch points are dropped.
std::vector<WorldModelTrajectoryPoint> BuildEgoFrenetReferencePath(
    const EgoState& ego, const WorldModelHistoryTrajectory& ego_history,
    const std::vector<WorldModelTrajectoryPoint>& predicted_path);

// Fills geometry, ego-frame kinematics, Frenet (s,l) on the ego history +
// predicted-path reference, SL-based TTC/THW, and EgoRegionMap overlap flags
// on |obstacle|.
// When acceleration is unavailable, estimates world ax/ay from filtered
// velocity derivatives and writes relative acceleration from that estimate.
// |prev_sl_s| may be null (no warm start); when non-null it is the last frame
// SL_s for this obstacle id and is used only as a local-window hint.
// When |frenet_projected| is non-null, it is set true iff Frenet projection
// succeeded this call (callers should only refresh warm-start s then).
void EnrichPredictionObstacle(
    const EgoState& ego, double ego_speed_mps, double timestamp_sec,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    const EgoRegionMap* region_map,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* accel_filter, const double* prev_sl_s,
    WorldModelObstacle* obstacle, bool* frenet_projected = nullptr);

// Drop filter / warm-start entries for ids that are no longer present.
void PruneObstacleAccelFilters(const std::vector<WorldModelObstacle>& obstacles,
                               ObstacleAccelFilterMap* filters);
void PruneObstacleSlWarmStarts(const std::vector<WorldModelObstacle>& obstacles,
                               ObstacleSlWarmStartMap* warm_starts);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_
