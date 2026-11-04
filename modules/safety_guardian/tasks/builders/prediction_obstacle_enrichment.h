/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

struct EgoFrontProjection {
  bool on_path = false;
  double s = 0.0;
  double ego_path_heading = 0.0;
};

// Parameters used when enriching a single obstacle. Defaults match collision /
// region-map geometry so bumper-aware gaps stay consistent with the rest of
// safety_guardian.
struct PredictionObstacleEnrichmentOptions {
  // Selected leads already supply velocity/acceleration. Reuse geometry,
  // projection and regions while bypassing the ordinary motion estimators.
  bool use_provided_kinematics = false;
  NativeSpeedKalmanOptions speed_accel;
  std::optional<double> fit_lead_s;
  double fit_lead_heading = 0.0;
  double ego_front_offset_m = 6.521;
  double ego_half_width_m = 1.3;
  // Prepared once per frame on the same reference used for obstacle SL.
  // Standalone enrichment callers may omit it; they compute it on demand.
  std::optional<EgoFrontProjection> ego_front_projection;
  // Soft upper bound written into obstacle.ttc_sec / thw_sec when there is no
  // meaningful closing risk (matches WorldModelObstacle field defaults).
  double no_risk_time_sec = 25.0;
  // Only treat an object as longitudinally relevant for TTC/THW when its
  // Frenet |SL_l| is below this gate (roughly one lane + margin).
  double longitudinal_risk_lat_gate_m = 4.0;
  // Soft TTC uses (gap − this) / closing; remaining ≤ 0 ⇒ TTC = 0.
  // Corridor membership and THW still use the raw bumper gap.
  double ttc_safety_margin_m = 0.8;

  // Temporary fixed confidence written onto every enriched obstacle.
  double default_confidence = 80.0;

  // Crossing second gate: lateral closing toward ego.
  double crossing_min_lat_closing_mps = 0.3;

  // Cut-in second gate: lateral closing toward ego, same-direction traffic.
  double cut_in_min_lat_closing_mps = 0.01;
  // Obstacle velocity along ego +x (absolute, not relative) must exceed this.
  double cut_in_min_forward_speed_mps = 1.0;

  // Ego-frame constant-acceleration Kalman (p, v, a) per axis.
  // Position is the trusted measurement; radar velocity is gated + down-weighted.
  double kinematic_min_dt_sec = 1.0e-3;
  double kinematic_max_dt_sec = 0.5;
  double kinematic_lon_jerk_std = 5.0;
  double kinematic_lat_jerk_std = 2.0;
  double kinematic_lon_pos_std_m = 0.6;
  double kinematic_lat_pos_std_m = 0.4;
  double kinematic_lon_vel_std_mps = 1.0;
  double kinematic_lat_vel_std_mps = 5.0;
  double kinematic_lon_vel_gate_mps = 8.0;
  double kinematic_lat_vel_gate_mps = 4.0;
  double kinematic_lon_accel_limit_mps2 = 6.0;
  double kinematic_lat_accel_limit_mps2 = 4.0;
  // Suppress legacy normal acceleration at large |SL_l| (fallback |y|) or
  // in ego_left_area / ego_right_area; retain native-speed tangential accel.
  // <=0 disables the |l| gate; the side-region gate remains enabled.
  double kinematic_zero_ay_abs_l_m = 2.5;

  // Direction source for obstacle.vx/vy; magnitude always comes from native.
  ObstacleDirectionSource direction_source = ObstacleDirectionSource::kKalman;
  double history_window_sec = 1.0;
  std::size_t fitted_min_points = 4;
  double fitted_min_dt_sec = 0.6;
  double fitted_min_displacement_m = 0.5;
  double fitted_min_speed_mps = 1.0;
  // History heading regression -> yaw rate (rad, rad/s). See
  // PredictionObstacleProcessingConfig::yaw_rate_*.
  bool yaw_rate_fit_enabled = true;
  double yaw_rate_fit_residual_gate_rad = 3.0 * M_PI / 180.0;
  double yaw_rate_max_heading_motion_diff_rad = 30.0 * M_PI / 180.0;
  double history_static_speed_mps = 0.2;
  double history_moving_speed_mps = 0.5;
  double history_static_max_displacement_m = 0.5;
  // Legacy configuration only; XY/Frenet residuals are diagnostic values.
  double history_fit_residual_gate_m = 0.3;
  double history_max_sample_gap_sec = 0.5;
  double history_max_dimension_change_m = 0.5;
  double history_max_dimension_change_ratio = 0.2;
  std::size_t history_static_confirm_samples = 3;
  std::size_t history_moving_confirm_samples = 3;

  // Frenet projection: local window around previous SL_s, with |Δs| validation
  // and full-path fallback when the warm start looks wrong (id jump / cut-across).
  double frenet_local_window_m = 10.0;
  double frenet_max_s_jump_m = 8.0;
};

// Cross-frame 1D CA Kalman state for one ego-frame axis (p, v, a).
struct ObstacleAxisKalmanState {
  bool initialized = false;
  double p = 0.0;
  double v = 0.0;
  double a = 0.0;
  double P[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
};

// Cross-frame kinematic filter: ego-frame lon/lat relative p-v-a.
// prev_world_* is the ego pose of the frame that owns lon/lat, so the next
// update can move that state into the new vehicle frame before predicting.
struct ObstacleAccelFilterState {
  NativeSpeedKalmanState speed_accel;
  bool has_prev = false;
  double prev_time_sec = 0.0;
  bool has_ego_pose = false;
  double prev_world_x = 0.0;
  double prev_world_y = 0.0;
  double prev_world_heading = 0.0;
  double prev_speed_mps = 0.0;
  double prev_lateral_speed_mps = 0.0;
  double prev_acceleration_mps2 = 0.0;
  double prev_lateral_acceleration_mps2 = 0.0;
  ObstacleAxisKalmanState lon;
  ObstacleAxisKalmanState lat;
};

using ObstacleAccelFilterMap =
    std::unordered_map<uint32_t, ObstacleAccelFilterState>;

// Per-obstacle previous Frenet s for local-window projection warm start.
using ObstacleSlWarmStartMap = std::unordered_map<uint32_t, double>;

// Cross-frame obstacle positions in the then-current ego frame, plus the ego
// world pose needed to transform those points into the latest ego frame.
struct ObstacleHistorySample {
  double t = 0.0;
  double ego_world_x = 0.0;
  double ego_world_y = 0.0;
  double ego_world_heading = 0.0;
  double obstacle_x = 0.0;
  double obstacle_y = 0.0;
  // Body heading in the same ego frame as obstacle_x/y.
  double obstacle_heading = std::numeric_limits<double>::quiet_NaN();
  // Original measurement retained when fitting coordinates are translated.
  double raw_obstacle_x = 0.0;
  double raw_obstacle_y = 0.0;
  double length = 0.0;
  double width = 0.0;
};

struct ObstacleHistoryBuffer {
  enum class MotionState { kUnknown, kStatic, kMoving };
  std::vector<ObstacleHistorySample> samples;
  MotionState motion_state = MotionState::kUnknown;
  std::size_t static_streak = 0;
  std::size_t moving_streak = 0;
  bool has_last_sample = false;
  double last_sample_time_sec = 0.0;
  std::string motion_state_source = "unknown";
  bool has_trend_velocity = false;
  double trend_world_vx = 0.0;
  double trend_world_vy = 0.0;
  // Front longitudinal CA gate (R1) hysteresis across frames.
  bool lon_ca_active = false;
  std::size_t lon_ca_enter_streak = 0;
  std::size_t lon_ca_exit_streak = 0;
};

using ObstacleHistoryMap = std::unordered_map<uint32_t, ObstacleHistoryBuffer>;

// Vehicle-frame Frenet reference: ego_history (world→vehicle) stitched to
// ego_predicted_trajectory.path_points. s=0 at current ego (0,0); history is
// negative s, predicted is positive. Near-duplicate stitch points are dropped.
std::vector<WorldModelTrajectoryPoint> BuildEgoFrenetReferencePath(
    const EgoState& ego, const WorldModelHistoryTrajectory& ego_history,
    const std::vector<WorldModelTrajectoryPoint>& predicted_path);

void PrepareEgoFrontProjection(
    const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    PredictionObstacleEnrichmentOptions* options);

// Fills geometry, ego-frame kinematics, Frenet (s,l) on the ego history +
// predicted-path reference, SL-based TTC/THW, and EgoRegionMap overlap flags
// on |obstacle|.
// Native vx/vy are snapshotted first. Relative (p,v,a) come from a CA Kalman
// that trusts position more than radar velocity. The state lives in the
// vehicle frame, so each update first carries it through ego motion; ego yaw
// is not treated as obstacle lateral speed. Perception ax/ay are ignored.
// Tracks also get a whole-window world-transformed history fit and an
// persistent unknown/static/moving state, including virtual targets. The caller
// also refreshes this state from legacy static evidence after classification.
// obstacle.vx/vy use native speed and options.direction_source for direction.
// An unavailable fitted direction falls back to the raw native vector.
// The independent [speed, acceleration] filter observes native speed magnitude
// at measurement time. Its signed tangential acceleration replaces the legacy
// vector's tangential part; has_acceleration tracks this estimate's validity.
// Adjacent-lane / large-|SL_l| suppression removes only the normal component;
// relative acceleration is refreshed from the resulting vector.
// |history| may be null (no fit). |prev_sl_s| may be null (no warm start);
// when non-null it is the last frame SL_s for this obstacle id.
// When |frenet_projected| is non-null, it is set true iff Frenet projection
// succeeded this call (callers should only refresh warm-start s then).
// measurement_ego owns the supplied obstacle coordinates: the current ego pose
// after spatial alignment, otherwise the pose at the measurement timestamp.
// timestamp_sec still belongs to the kinematic filter. Omitted
// measurement arguments use ego/timestamp_sec; NaN measurement time invalidates
// history and speed acceleration. Repeated measurements never advance the
// native-speed filter or motion/deceleration confirmation.
bool ProjectHistoryFitLead(const std::vector<WorldModelTrajectoryPoint>& path,
                           double x, double y, double* s);

void EnrichPredictionObstacle(
    const EgoState& ego, double ego_speed_mps, double timestamp_sec,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    const EgoRegionMap* region_map,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* accel_filter, const double* prev_sl_s,
    WorldModelObstacle* obstacle, bool* frenet_projected = nullptr,
    ObstacleHistoryBuffer* history = nullptr,
    const EgoState* measurement_ego = nullptr,
    double measurement_timestamp_sec = -1.0);

// Legacy static evidence immediately refreshes the same target state. A fresh
// but uncertain history retains it until consecutive valid movement confirms.
void ApplyLegacyStaticEvidence(bool legacy_static, ObstacleHistoryBuffer* history,
                               WorldModelObstacle* obstacle);

// Drop filter / warm-start entries for ids that are no longer present.
void PruneObstacleAccelFilters(const std::vector<WorldModelObstacle>& obstacles,
                               ObstacleAccelFilterMap* filters);
void PruneObstacleSlWarmStarts(const std::vector<WorldModelObstacle>& obstacles,
                               ObstacleSlWarmStartMap* warm_starts);
void PruneObstacleHistories(const std::vector<WorldModelObstacle>& obstacles,
                            ObstacleHistoryMap* histories);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PREDICTION_OBSTACLE_ENRICHMENT_H_
