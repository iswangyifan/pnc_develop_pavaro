/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_
#define SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

struct SuggestedAction {
  // Side to suppress. NOT_LEFT / NOT_RIGHT / NOT_BOTH forbid that side.
  LateralNotAction lateral_not_action = LateralNotAction::NONE;
  // NOT_BRAKE forbids braking. Optional; rear-fast leaves this NONE.
  LonNotAction lon_not_action = LonNotAction::NONE;
  // Lateral dodge floor; sign: +right / -left. nullopt = Action uses config.
  std::optional<double> min_lateral_offset_m;
  // Brake target deceleration (positive m/s^2). nullopt = Action uses box max.
  std::optional<double> target_deceleration_mps2;
};

struct ObstacleCollisionDetails {
  uint32_t obstacle_id = 0;
  std::string target_id;
  uint32_t obstacle_type = 0;
  RiskDirection direction = RiskDirection::FRONT;
  double ttc_sec = 1.0e9;
  double time_to_overlap_sec = 1.0e9;
  double longitudinal_distance_m = 1.0e9;
  double lateral_distance_m = 1.0e9;
  double center_distance_m = 1.0e9;
  // Longitudinal RSS required gap (m). FRONT only; otherwise 1e9.
  double d_rss_m = 1.0e9;
  double confidence = 0.0;
  // Computed required ego deceleration (m/s^2). 1e9 = unset.
  double req_decel_mps2 = 1.0e9;
  // True when CapObstacle (non_primary) or CapShortTracked demoted ≥IMM→WARNING.
  bool capped = false;
  // "non_primary" | "tracking_times"; empty when capped=false.
  std::string cap_reason;
  // Alarm gate that admitted this evidence, e.g. corridor_ds / corridor_coll_ttc.
  // Empty for tasks that do not stamp a gate.
  std::string gate;
  // CollisionContactRegion string; set only when has_collision.
  std::string contact;
  // Decision bumper/rear gap (m). 1e9 = unset.
  double gap_m = 1.0e9;
  // Front-VRU opening exempt; has_opening_exempt=false means unset.
  bool has_opening_exempt = false;
  bool opening_exempt = false;
  // Grade arms that decide IMMINENT. Unset when has_grade_arms=false.
  bool has_grade_arms = false;
  bool ttc_hit = false;
  bool gap_hit = false;
  bool decel_hit = false;
};

struct ObstacleNearDetails {
  uint32_t obstacle_id = 0;
  // Reserved for side risks: leave empty; EvidenceTargetId falls back to id.
  std::string target_id;
  uint32_t obstacle_type = 0;
  bool hit_left = false;
  bool hit_right = false;
  double gap_m = 1.0e9;
  // Lateral approach TTC from gap / v_close. Do not store body-contact TTC here.
  double ttc_lat_sec = 1.0e9;
  // Body contact TTC; 1e9 = unset (non-collision gates).
  double ttc_coll_sec = 1.0e9;
  double v_close_mps = 0.0;
  // Reserved / unused for side risks (stop filling SL center distances).
  double longitudinal_distance_m = 1.0e9;
  double lateral_distance_m = 1.0e9;
  double confidence = 0.0;
  // Trigger gate name, e.g. hr_dwell / imminent_coll / imminent_gap.
  std::string gate;
  // CollisionContactRegion string; set only for collision gates.
  std::string contact;
  // Body ContourGap; 1e9 = unset.
  double body_gap_m = 1.0e9;
  // Side cut-out; has_cutout=false means unset.
  bool has_cutout = false;
  bool cutout = false;
  // "tractor" | "ego"; empty = unset.
  std::string imm_rear_mode;
  bool lon_departing = false;
  bool has_lon_gap_rate = false;
  double lon_gap_rate_mps = 0.0;
  // Side squeeze: front has not passed the tractor rear, or longitudinal
  // extent is unknown. Body tightening matches cut-out unless the target is
  // also faster than ego and moving laterally away (then D-IMM / Path E stay off).
  // Side VRU: front has not passed the tractor rear (TTC tier only).
  // Unset when has_behind_imm_rear=false.
  bool has_behind_imm_rear = false;
  bool behind_imm_rear = false;
  // True when CapObstacle (non_primary) or CapShortTracked demoted ≥IMM→WARNING.
  bool capped = false;
  // "non_primary" | "tracking_times"; empty when capped=false.
  std::string cap_reason;
};

// Optional debug fields for BuildObstacleNearEvidence / side Append.
struct ObstacleNearDebugFields {
  const char* gate = nullptr;
  const char* contact = nullptr;
  double ttc_coll_sec = 1.0e9;
  double body_gap_m = 1.0e9;
  bool has_cutout = false;
  bool cutout = false;
  const char* imm_rear_mode = nullptr;
  bool lon_departing = false;
  bool has_lon_gap_rate = false;
  double lon_gap_rate_mps = 0.0;
  bool has_behind_imm_rear = false;
  bool behind_imm_rear = false;
};

struct EgoPlanningDetails {
  std::string side;
  std::string metric_name;
  double metric_value = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
  int oscillation_count = 0;
};

struct EgoDynamicsDetails {
  std::string metric_name;
  double metric_value = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
};

using RiskDetails = std::variant<ObstacleCollisionDetails, ObstacleNearDetails,
                                 EgoPlanningDetails, EgoDynamicsDetails>;

struct RiskEvidence {
  std::string evidence_id;
  std::string evidence_key;
  RiskType type = RiskType::UNKNOWN;
  RiskSeverity severity = RiskSeverity::NONE;
  RiskDetails details;
  SuggestedAction suggested_action;
  std::string reason;
  // True when this written evidence was WARNING→IMMINENT by observer
  // emergency confirm (ego hazard OR lead leader_veh_safe_stop_req rising
  // edge). Hold stays false.
  bool upgraded_by_observer_emergency = false;
};

inline bool IsObstacleRiskType(RiskType type) {
  switch (type) {
    case RiskType::FRONT_VEHICLE:
    case RiskType::FRONT_VRU:
    case RiskType::FRONT_BLIND_ZONE:
    case RiskType::SIDE_SQUEEZE:
    case RiskType::SIDE_VRU:
    case RiskType::REAR_FAST_APPROACH:
    case RiskType::WRONG_WAY:
    case RiskType::PLATOON_LEAD_FCW:
    case RiskType::OCC_BODY_COLLISION:
      return true;
    default:
      return false;
  }
}

inline bool IsPrimarySearchRiskType(RiskType type) {
  return IsObstacleRiskType(type) && type != RiskType::FRONT_BLIND_ZONE &&
         type != RiskType::OCC_BODY_COLLISION;
}

// Types eligible for observer-emergency WARNING→IMMINENT upgrade.
inline bool IsObserverEmergencyUpgradeableType(RiskType type) {
  return IsPrimarySearchRiskType(type) || type == RiskType::FRONT_BLIND_ZONE ||
         type == RiskType::EGO_CROSSLANE ||
         type == RiskType::EGO_ROAD_DEPARTURE || type == RiskType::EGO_SWAY;
}

inline bool IsSideDodgeFirstType(RiskType type) {
  return type == RiskType::SIDE_SQUEEZE || type == RiskType::SIDE_VRU;
}

// Risk types whose safety response may be a lateral (steering) maneuver.
// Excluded on purpose:
//   - all EGO_* (dynamics/planning diagnostics): their only valid response is
//     longitudinal (brake) or alarm only; steering would be a lateral dodge
//     with nothing to dodge. EGO_ROAD_DEPARTURE is handled by ELKA separately.
//   - REAR_FAST_APPROACH: its LateralNotAction forbids a side; it is NOT a
//     steer command (see risk_common.h).
//   - FRONT_BLIND_ZONE: WARNING-only, never reaches IMMINENT.
inline bool IsLateralSteeringRiskType(RiskType type) {
  switch (type) {
    case RiskType::FRONT_VEHICLE:
    case RiskType::FRONT_VRU:
    case RiskType::SIDE_SQUEEZE:
    case RiskType::SIDE_VRU:
    case RiskType::WRONG_WAY:
    case RiskType::PLATOON_LEAD_FCW:
    case RiskType::OCC_BODY_COLLISION:
      return true;
    default:
      return false;
  }
}

inline bool ForbidsLeft(LateralNotAction action) {
  return action == LateralNotAction::NOT_LEFT ||
         action == LateralNotAction::NOT_BOTH;
}

inline bool ForbidsRight(LateralNotAction action) {
  return action == LateralNotAction::NOT_RIGHT ||
         action == LateralNotAction::NOT_BOTH;
}

inline bool ForbidsBrake(LonNotAction action) {
  return action == LonNotAction::NOT_BRAKE;
}

inline bool RequiresSuggestedAction(RiskSeverity severity) {
  return static_cast<int>(severity) >=
         static_cast<int>(RiskSeverity::IMMINENT);
}

inline double PiecewiseClampLookup(const double* xs, const double* ys, int n,
                                   double x) {
  if (xs == nullptr || ys == nullptr || n <= 0) {
    return 0.0;
  }
  if (x <= xs[0]) {
    return ys[0];
  }
  if (x >= xs[n - 1]) {
    return ys[n - 1];
  }
  for (int i = 1; i < n; ++i) {
    if (x <= xs[i]) {
      const double span = xs[i] - xs[i - 1];
      const double t = span > 1.0e-9 ? (x - xs[i - 1]) / span : 0.0;
      return ys[i - 1] + t * (ys[i] - ys[i - 1]);
    }
  }
  return ys[n - 1];
}

// Matches lon_safety max_ego_brake_decel_table_ (negative m/s^2).
inline double RssEgoMaxBrakeDecelMps2(double ego_speed_mps) {
  static const double kSpeedMps[] = {
      0.0,        10.0 / 3.6, 20.0 / 3.6, 30.0 / 3.6, 40.0 / 3.6,
      50.0 / 3.6, 60.0 / 3.6, 70.0 / 3.6, 80.0 / 3.6, 90.0 / 3.6};
  static const double kDecelMps2[] = {-5.0, -5.0, -5.0, -5.0, -5.0,
                                      -5.0, -5.5, -5.6, -5.8, -5.9};
  return PiecewiseClampLookup(kSpeedMps, kDecelMps2, 10, ego_speed_mps);
}

// Matches lon_safety safe_dist_buffer_table_ (relative speed in km/h).
inline double RssSafeDistanceBufferM(double relative_speed_kph) {
  static const double kSpeedKph[] = {0.0, 10.0, 20.0, 40.0, 60.0, 80.0};
  static const double kBufferM[] = {2.0, 2.0, 2.0, 2.0, 3.5, 3.5};
  return PiecewiseClampLookup(kSpeedKph, kBufferM, 6, relative_speed_kph);
}

// lon_safety CheckObsSafety d_min. Speeds in m/s, result in meters.
inline double ComputeLongitudinalRssDistanceM(double ego_speed_mps,
                                              double lead_speed_mps) {
  constexpr double kResponseTimeSec = 0.4;
  constexpr double kEgoMaxAccMps2 = 2.0;
  constexpr double kLeadBrakeDecelMps2 = -6.0;
  const double ego_speed = std::fmax(0.0, ego_speed_mps);
  const double lead_speed = std::fmax(0.0, lead_speed_mps);
  const double term1 = ego_speed * kResponseTimeSec;
  const double term2 =
      0.5 * kEgoMaxAccMps2 * kResponseTimeSec * kResponseTimeSec;
  const double speed_after_reaction =
      ego_speed + kResponseTimeSec * kEgoMaxAccMps2;
  const double ego_brake = RssEgoMaxBrakeDecelMps2(ego_speed);
  const double term3 =
      (speed_after_reaction * speed_after_reaction) / (ego_brake * 2.0);
  const double term4 =
      (lead_speed * lead_speed) / (2.0 * kLeadBrakeDecelMps2);
  const double relative_speed_kph = std::fabs(ego_speed - lead_speed) * 3.6;
  const double buffer_m = RssSafeDistanceBufferM(relative_speed_kph);
  return std::fmax(0.0, term1 + term2 - term3 + term4 + buffer_m);
}

// left/right are the sides to suppress, not the dodge direction.
inline LateralNotAction MakeLateralNotAction(bool left, bool right) {
  if (left && right) {
    return LateralNotAction::NOT_BOTH;
  }
  if (left) {
    return LateralNotAction::NOT_LEFT;
  }
  if (right) {
    return LateralNotAction::NOT_RIGHT;
  }
  return LateralNotAction::NONE;
}

inline SuggestedAction MakeSuggestedAction(bool left, bool right,
                                          bool forbid_brake) {
  SuggestedAction action;
  action.lateral_not_action = MakeLateralNotAction(left, right);
  action.lon_not_action =
      forbid_brake ? LonNotAction::NOT_BRAKE : LonNotAction::NONE;
  return action;
}

inline void FillSuggestedAction(RiskEvidence* evidence) {
  if (evidence == nullptr) {
    return;
  }
  const LateralNotAction lateral_not_action =
      evidence->suggested_action.lateral_not_action;
  const LonNotAction lon_not_action = evidence->suggested_action.lon_not_action;
  const std::optional<double> min_lateral_offset_m =
      evidence->suggested_action.min_lateral_offset_m;
  const std::optional<double> target_deceleration_mps2 =
      evidence->suggested_action.target_deceleration_mps2;
  evidence->suggested_action = SuggestedAction{};
  evidence->suggested_action.lateral_not_action = lateral_not_action;
  evidence->suggested_action.lon_not_action = lon_not_action;
  evidence->suggested_action.min_lateral_offset_m = min_lateral_offset_m;
  evidence->suggested_action.target_deceleration_mps2 =
      target_deceleration_mps2;
}

inline RiskDirection DirectionFromSides(bool left, bool right) {
  if (left && !right) {
    return RiskDirection::LEFT;
  }
  if (right && !left) {
    return RiskDirection::RIGHT;
  }
  return left && right ? RiskDirection::NONE : RiskDirection::FRONT;
}

inline std::string ObstacleTargetId(uint32_t obstacle_id,
                                    const std::string& target_id) {
  if (!target_id.empty()) {
    return target_id;
  }
  return obstacle_id == 0 ? std::string() : std::to_string(obstacle_id);
}

inline std::string EvidenceTargetId(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return ObstacleTargetId(collision->obstacle_id, collision->target_id);
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return ObstacleTargetId(near->obstacle_id, near->target_id);
  }
  return std::string();
}

inline double EvidenceTtcSec(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->ttc_sec;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->ttc_lat_sec;
  }
  return 1.0e9;
}

inline double EvidenceConfidence(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->confidence;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->confidence;
  }
  return 0.0;
}

inline double EvidenceLongitudinalDistanceM(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->longitudinal_distance_m;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->longitudinal_distance_m;
  }
  return 1.0e9;
}

inline double EvidenceLateralDistanceM(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->lateral_distance_m;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->lateral_distance_m;
  }
  return 1.0e9;
}

inline double EvidenceCenterDistanceM(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->center_distance_m;
  }
  return 1.0e9;
}

inline double EvidenceGapM(const RiskEvidence& evidence) {
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->gap_m;
  }
  return 1.0e9;
}

inline RiskDirection EvidenceDirection(const RiskEvidence& evidence) {
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    return collision->direction;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return DirectionFromSides(near->hit_left, near->hit_right);
  }
  return RiskDirection::NONE;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_
