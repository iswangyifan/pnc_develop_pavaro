/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_RISK_EVIDENCE_BUILDER_H_
#define SAFETY_GUARDIAN_COMMON_RISK_RISK_EVIDENCE_BUILDER_H_

#include <cmath>
#include <optional>
#include <string>

#include "common/risk/risk_evidence.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

inline double ObstacleConfidence(const WorldModelObstacle& obstacle) {
  double confidence = obstacle.confidence;
  if (confidence > 1.0) {
    confidence *= 0.01;
  }
  return confidence > 0.0 ? confidence : 0.8;
}

inline void FillObstacleCollisionDetails(const WorldModelObstacle& obstacle,
                                         RiskDirection direction,
                                         ObstacleCollisionDetails* details,
                                         const EgoState* ego = nullptr) {
  if (details == nullptr) {
    return;
  }
  details->obstacle_id = obstacle.id;
  details->target_id = std::to_string(obstacle.id);
  details->obstacle_type = static_cast<uint32_t>(obstacle.type);
  details->direction = direction;
  details->ttc_sec = obstacle.ttc_sec;
  if (obstacle.collision_info.has_collision &&
      std::isfinite(obstacle.collision_info.ttc_sec) &&
      obstacle.collision_info.ttc_sec < 1.0e8) {
    details->ttc_sec = obstacle.collision_info.ttc_sec;
    details->time_to_overlap_sec = obstacle.collision_info.ttc_sec;
  }
  details->longitudinal_distance_m = obstacle.sl_coordinate.SL_s;
  details->lateral_distance_m = std::fabs(obstacle.sl_coordinate.SL_l);
  details->center_distance_m = std::hypot(obstacle.x, obstacle.y);
  details->confidence = ObstacleConfidence(obstacle);
  if (direction == RiskDirection::FRONT && ego != nullptr && ego->valid) {
    const double lead_speed = std::fmax(
        0.0, obstacle.vx * std::cos(ego->loc_heading) +
                 obstacle.vy * std::sin(ego->loc_heading));
    details->d_rss_m = ComputeLongitudinalRssDistanceM(
        std::fmax(0.0, ego->speed_mps), lead_speed);
  }
}

inline void FillObstacleNearDetails(const WorldModelObstacle& obstacle,
                                    bool hit_left, bool hit_right,
                                    ObstacleNearDetails* details) {
  if (details == nullptr) {
    return;
  }
  details->obstacle_id = obstacle.id;
  // Leave target_id empty for side risks; EvidenceTargetId uses obstacle_id.
  details->obstacle_type = static_cast<uint32_t>(obstacle.type);
  details->hit_left = hit_left;
  details->hit_right = hit_right;
  // Do not fill SL longitudinal/lateral distances: they collide semantically
  // with decision gap_m in the sim Inspector.
  details->confidence = ObstacleConfidence(obstacle);
}

inline void ApplyObstacleNearDebugFields(const ObstacleNearDebugFields& dbg,
                                         ObstacleNearDetails* details) {
  if (details == nullptr) {
    return;
  }
  if (dbg.gate != nullptr) {
    details->gate = dbg.gate;
  }
  if (dbg.contact != nullptr && dbg.contact[0] != '\0') {
    details->contact = dbg.contact;
  }
  details->ttc_coll_sec = dbg.ttc_coll_sec;
  details->body_gap_m = dbg.body_gap_m;
  details->has_cutout = dbg.has_cutout;
  details->cutout = dbg.cutout;
  if (dbg.imm_rear_mode != nullptr && dbg.imm_rear_mode[0] != '\0') {
    details->imm_rear_mode = dbg.imm_rear_mode;
  }
  details->lon_departing = dbg.lon_departing;
  details->has_lon_gap_rate = dbg.has_lon_gap_rate;
  details->lon_gap_rate_mps = dbg.lon_gap_rate_mps;
  details->has_behind_imm_rear = dbg.has_behind_imm_rear;
  details->behind_imm_rear = dbg.behind_imm_rear;
}

inline RiskEvidence BuildObstacleCollisionEvidence(
    RiskType type, RiskSeverity severity, const char* reason,
    RiskDirection direction, const SuggestedAction& suggested_action,
    const WorldModelObstacle* obstacle, const EgoState* ego = nullptr) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = severity;
  evidence.reason = reason == nullptr ? "" : reason;
  evidence.suggested_action = suggested_action;
  ObstacleCollisionDetails details;
  details.direction = direction;
  if (obstacle != nullptr) {
    FillObstacleCollisionDetails(*obstacle, direction, &details, ego);
  }
  evidence.details = details;
  FillSuggestedAction(&evidence);
  return evidence;
}

inline RiskEvidence BuildObstacleNearEvidence(
    RiskType type, RiskSeverity severity, const char* reason, bool hit_left,
    bool hit_right, const SuggestedAction& suggested_action,
    const WorldModelObstacle* obstacle, double gap_m, double ttc_lat_sec,
    double v_close_mps,
    const ObstacleNearDebugFields& dbg = ObstacleNearDebugFields{}) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = severity;
  evidence.reason = reason == nullptr ? "" : reason;
  evidence.suggested_action = suggested_action;
  ObstacleNearDetails details;
  details.hit_left = hit_left;
  details.hit_right = hit_right;
  details.gap_m = gap_m;
  details.ttc_lat_sec = ttc_lat_sec;
  details.v_close_mps = v_close_mps;
  ApplyObstacleNearDebugFields(dbg, &details);
  if (obstacle != nullptr) {
    FillObstacleNearDetails(*obstacle, hit_left, hit_right, &details);
    details.gap_m = gap_m;
    details.ttc_lat_sec = ttc_lat_sec;
    details.v_close_mps = v_close_mps;
    ApplyObstacleNearDebugFields(dbg, &details);
  }
  evidence.details = details;
  FillSuggestedAction(&evidence);
  return evidence;
}

inline RiskEvidence BuildEgoPlanningEvidence(
    RiskType type, const std::string& reason, const std::string& side,
    const std::string& metric_name, double metric_value,
    const std::string& metric_unit, double duration_sec,
    int oscillation_count = 0,
    RiskSeverity severity = RiskSeverity::WARNING) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = severity;
  evidence.reason = reason;
  EgoPlanningDetails details;
  details.side = side;
  details.metric_name = metric_name;
  details.metric_value = metric_value;
  details.metric_unit = metric_unit;
  details.duration_sec = duration_sec;
  details.oscillation_count = oscillation_count;
  evidence.details = details;
  return evidence;
}

inline RiskEvidence BuildEgoDynamicsEvidence(
    RiskType type, const std::string& reason, const std::string& metric_name,
    double metric_value, const std::string& metric_unit, double duration_sec) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = reason;
  EgoDynamicsDetails details;
  details.metric_name = metric_name;
  details.metric_value = metric_value;
  details.metric_unit = metric_unit;
  details.duration_sec = duration_sec;
  evidence.details = details;
  return evidence;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_RISK_EVIDENCE_BUILDER_H_
