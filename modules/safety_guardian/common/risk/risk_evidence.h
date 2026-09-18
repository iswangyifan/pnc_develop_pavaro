/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_
#define SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_

#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

struct SuggestedAction {
  LateralNotAction lateral_not_action = LateralNotAction::NONE;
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
  double confidence = 0.0;
};

struct ObstacleNearDetails {
  uint32_t obstacle_id = 0;
  std::string target_id;
  uint32_t obstacle_type = 0;
  bool hit_left = false;
  bool hit_right = false;
  double gap_m = 1.0e9;
  double ttc_lat_sec = 1.0e9;
  double v_close_mps = 0.0;
  double longitudinal_distance_m = 1.0e9;
  double lateral_distance_m = 1.0e9;
  double confidence = 0.0;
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
};

inline bool IsObstacleRiskType(RiskType type) {
  switch (type) {
    case RiskType::FRONT_VEHICLE:
    case RiskType::FRONT_VRU:
    case RiskType::FRONT_BLIND_ZONE:
    case RiskType::SIDE_SQUEEZE:
    case RiskType::SIDE_MERGING:
    case RiskType::SIDE_VRU:
    case RiskType::REAR_FAST_APPROACH:
    case RiskType::MULTIPLE_VRU:
    case RiskType::VRU_ABNORMAL:
    case RiskType::POTENTIAL_CUT_IN:
    case RiskType::WRONG_WAY:
    case RiskType::PLATOON_LEAD_FCW:
      return true;
    default:
      return false;
  }
}

inline bool IsPrimarySearchRiskType(RiskType type) {
  return IsObstacleRiskType(type) && type != RiskType::REAR_FAST_APPROACH &&
         type != RiskType::FRONT_BLIND_ZONE;
}

inline bool IsSideDodgeFirstType(RiskType type) {
  return type == RiskType::SIDE_SQUEEZE || type == RiskType::SIDE_MERGING ||
         type == RiskType::SIDE_VRU;
}

inline bool ForbidsLeft(LateralNotAction action) {
  return action == LateralNotAction::LEFT || action == LateralNotAction::BOTH;
}

inline bool ForbidsRight(LateralNotAction action) {
  return action == LateralNotAction::RIGHT || action == LateralNotAction::BOTH;
}

inline bool ForbidsBrake(LonNotAction action) {
  return action == LonNotAction::BRAKE;
}

inline LateralNotAction MakeLateralNotAction(bool forbid_left,
                                             bool forbid_right) {
  if (forbid_left && forbid_right) {
    return LateralNotAction::BOTH;
  }
  if (forbid_left) {
    return LateralNotAction::LEFT;
  }
  if (forbid_right) {
    return LateralNotAction::RIGHT;
  }
  return LateralNotAction::NONE;
}

inline SuggestedAction MakeSuggestedAction(bool forbid_left, bool forbid_right,
                                           bool allow_brake) {
  SuggestedAction action;
  action.lateral_not_action = MakeLateralNotAction(forbid_left, forbid_right);
  action.lon_not_action =
      allow_brake ? LonNotAction::NONE : LonNotAction::BRAKE;
  return action;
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
