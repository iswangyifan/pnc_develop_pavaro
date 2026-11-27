/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_
#define SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

enum class ResponseTrajectoryType {
  NONE = 0,
  WARNING = 1,
  BRAKE = 2,
  LATERAL_LEFT = 3,
  LATERAL_RIGHT = 4,
  EMERGENCY_BRAKE = 5,
};

enum class LateralBand {
  NONE = 0,
  IN_LANE = 1,
  NEIGHBOR = 2,
};

struct ResponseTrajectoryPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double s = 0.0;
  double v = 0.0;
  double relative_time = 0.0;
  bool dynamics_valid = false;
  double acceleration = 0.0;
  double curvature = 0.0;
  double steering_feedforward = 0.0;
  bool trailer_state_valid = false;
  double trailer_x = 0.0;
  double trailer_y = 0.0;
  double trailer_heading = 0.0;
  double articulation_angle = 0.0;
};

// Closed lateral interval on the /pnc/ref_lines LEAD_VEHICLE reference. l > 0
// is left.
struct LateralLInterval {
  double l_min = 0.0;
  double l_max = 0.0;
};

// Passable lateral gaps on the lead reference line. Occupied l is the union
// over t = 0..2s (dt = 0.2s) for moving obstacles with is_debug_obstacle==1,
// plus matching static obstacles at t = 0 only, plus hard road boundaries
// and OCC guardrail polylines. Other OCC polygons are ignored. At each t,
// predicted obstacle poses are brought into the current ego frame and tested
// against [rear_bumper - 5m, front_bumper + max(3m, v * 0.5s)] for movers;
// statics/boundaries/guardrails use front_bumper + max(3m, v * 3s).
// window_back_m / window_front_m store the rear pad and the moving front margin.
struct LateralFreeLSpace {
  bool valid = false;
  std::string invalid_reason;
  double ego_s_m = 0.0;
  double window_back_m = 5.0;
  double window_front_m = 3.0;
  double horizon_sec = 2.5;
  // Moving obstacles keep l / heading frozen after this time (s still
  // follows the prediction); <= 0 means no freeze. Crossing trajectories
  // (displacement angle >= crossing_heading_deg) are never frozen.
  double lateral_horizon_sec = -1.0;
  double vru_lateral_horizon_sec = -1.0;
  double crossing_heading_deg = 45.0;
  double sample_dt_sec = 0.2;
  int sample_count = 0;
  int ref_point_count = 0;
  int moving_obstacle_count = 0;
  int lateral_frozen_trajectory_count = 0;
  int crossing_trajectory_count = 0;
  int boundary_sample_count = 0;
  // True only for retained boundary samples that project inside the s window.
  bool has_left_boundary = false;
  bool has_right_boundary = false;
  // Whole virtual boundaries omitted after a confirmed leader crossing.
  std::vector<std::string> ignored_virtual_boundary_ids;
  double ego_half_width_m = 0.0;
  double lat_search_buffer_m = 0.2;
  double lat_search_min_width_m = 0.2;
  // Base domain half-width. passable is additionally capped by the configured
  // no-boundary-side domain where no road edge is usable; occupied is unchanged.
  double lateral_domain_m = 12.0;
  double obstacle_buffer_m = 0.0;
  // PEDESTRIAN / BICYCLE inflate; < 0 means they use obstacle_buffer_m.
  double vru_obstacle_buffer_m = -1.0;
  double ego_l_m = 0.0;
  std::vector<LateralLInterval> occupied;
  std::vector<LateralLInterval> passable;
  // Vehicle-center search intervals. At most one continuous interval on
  // each side of l = 0. A passable gap that crosses 0 is split into
  // [l_min, 0] and [0, l_max]; otherwise the nearest left gap and nearest
  // right gap are kept. Farther same-side leftovers stay in passable for
  // debug. Each selected gap is then shrunk to
  // [a + half_width + buffer, b - half_width - buffer] and dropped when
  // (l_max - l_min) < lat_search_min_width_m. A gap that originally crossed
  // 0 is shrunk as a whole before the split, so the vehicle can still sit
  // near l = 0. TrajectorySearchTask samples offsets as
  // (target_l - ego_l_m) inside these intervals.
  std::vector<LateralLInterval> lat_search_space;
};

struct TrajectorySearchSpace {
  LateralFreeLSpace lateral_free_l;
};

struct LateralEscapeStitchSample {
  double s = 0.0;
  double l = 0.0;
  double dl = 0.0;
  double ddl = 0.0;
};

// Previous selected path in LEAD Frenet coordinates. Empty samples retain
// the existing quintic representation; pursuit paths store sampled states.
struct LateralEscapeQuinticStitch {
  bool valid = false;
  // Keep the fallback's acceleration-limited generator during continuation.
  bool acceleration_limited = false;
  std::array<double, 6> coeffs{};
  double total_s_m = 0.0;
  std::vector<LateralEscapeStitchSample> samples;
};

struct TrajectoryCheckResult {
  bool valid = false;
  bool collision_free = false;
  bool road_boundary_valid = false;
  bool dynamics_valid = false;
  bool trailer_valid = false;
  bool control_reachable = false;
  double min_distance_m = std::numeric_limits<double>::infinity();
  std::string rejection_reason;
};

struct StrongBrakeDebug {
  bool enabled = false;
  bool allowed = false;
  bool rear_checked = false;
  bool rear_valid = false;
  bool rear_collision = false;
  uint64_t frame_sequence_num = 0;
  double frame_time_sec = 0.0;
  double allowed_decel_mps2 = 0.0;
  double requested_decel_mps2 = 0.0;
  double overlap_m = 0.0;
  double curvature_check_distance_m = 0.0;
  std::array<double, 3> average_radius_m = {{0.0, 0.0, 0.0}};
  std::string target_id;
  std::string reason = "disabled";
};

struct SelectedTrajectory {
  StrongBrakeDebug strong_brake;
  bool rear_collision_vetoed_brake = false;
  bool valid = false;
  bool collision_avoidable = false;
  bool dynamics_valid = false;
  bool trailer_jointed = false;
  bool trailer_trajectory_valid = false;
  ResponseTrajectoryType type = ResponseTrajectoryType::NONE;
  uint64_t trajectory_id = 0;
  std::vector<std::string> evidence_ids;
  double create_time_sec = 0.0;
  double valid_until_sec = 0.0;
  double horizon_sec = 0.0;
  RiskSeverity severity = RiskSeverity::NONE;
  RiskType source = RiskType::UNKNOWN;
  std::string target_id;
  int direction = 0;
  LateralBand lateral_band = LateralBand::NONE;
  double lateral_shift_m = 0.0;
  double deceleration_mps2 = 0.0;
  bool sticky_target_valid = false;
  double sticky_target_l_m = 0.0;
  bool current_target_valid = false;
  double current_target_l_m = 0.0;
  double current_target_dl_m = 0.0;
  LateralEscapeQuinticStitch stitch;
  std::vector<ResponseTrajectoryPoint> points;
  TrajectoryCheckResult check;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_
