/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ledger.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace classified_alarm {

constexpr double kDegToRad = M_PI / 180.0;
// Pedestrian / bicycle / cart / motorcycle typical extent. Car and truck
// boxes mislabeled as PEDESTRIAN in this bag were 4.0x1.6 m and 6–12 m.
constexpr double kMaxVruLengthM = 3.0;
constexpr double kMaxVruWidthM = 2.0;

inline bool IsVehicleSubType(
    WorldModelObstacle::ObstacleSubType sub_type) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  switch (sub_type) {
    case SubType::ST_CAR:
    case SubType::ST_LIGHT_TRUCK:
    case SubType::ST_TOW_TRUCK:
    case SubType::ST_TRAILER:
    case SubType::ST_FREIGHT_HAULER:
    case SubType::ST_ENGINEERING_TRUCK:
    case SubType::ST_BUS:
    case SubType::ST_FIRE_ENGINE:
    case SubType::ST_NONSTANDARD_VEHICLE:
      return true;
    default:
      return false;
  }
}

inline bool IsVruSubType(WorldModelObstacle::ObstacleSubType sub_type) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  return sub_type == SubType::ST_PEDESTRIAN || sub_type == SubType::ST_CART ||
         sub_type == SubType::ST_MOTORCYCLE ||
         sub_type == SubType::ST_TRICYCLE;
}

inline bool IsVruType(WorldModelObstacle::ObstacleType type) {
  return type == WorldModelObstacle::ObstacleType::PEDESTRIAN ||
         type == WorldModelObstacle::ObstacleType::BICYCLE;
}

inline bool FitsVruSize(const WorldModelObstacle& obstacle) {
  const bool has_length =
      std::isfinite(obstacle.length) && obstacle.length > 0.0;
  const bool has_width =
      std::isfinite(obstacle.width) && obstacle.width > 0.0;
  if (!has_length && !has_width) {
    return true;
  }
  if (has_length && obstacle.length > kMaxVruLengthM) {
    return false;
  }
  if (has_width && obstacle.width > kMaxVruWidthM) {
    return false;
  }
  return true;
}

inline bool IsVehicle(const WorldModelObstacle& obstacle) {
  if (IsVruSubType(obstacle.sub_type)) {
    return false;
  }
  if (IsVehicleSubType(obstacle.sub_type)) {
    return true;
  }
  return obstacle.type == WorldModelObstacle::ObstacleType::VEHICLE;
}

inline bool IsVru(const WorldModelObstacle& obstacle) {
  if (IsVehicleSubType(obstacle.sub_type) || !FitsVruSize(obstacle)) {
    return false;
  }
  if (IsVruSubType(obstacle.sub_type)) {
    return true;
  }
  return IsVruType(obstacle.type);
}

inline double ObstacleSpeedMps(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

inline double HeadingAbsDiffDeg(const WorldModelObstacle& obstacle,
                                const EgoState& ego) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.loc_heading)) {
    return 180.0;
  }
  return std::fabs(geometry::NormalizeAngle(obstacle.heading -
                                            ego.loc_heading)) /
         kDegToRad;
}

inline bool IsSameDirection(const WorldModelObstacle& obstacle,
                            const EgoState& ego,
                            double max_heading_diff_deg) {
  return HeadingAbsDiffDeg(obstacle, ego) <= max_heading_diff_deg;
}

inline bool IsOppositeDirection(const WorldModelObstacle& obstacle,
                                const EgoState& ego,
                                double min_heading_diff_deg) {
  return HeadingAbsDiffDeg(obstacle, ego) >= min_heading_diff_deg;
}

inline double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

inline const char* Yn(bool value) { return value ? "Y" : "N"; }

inline const char* ContactRegionName(CollisionContactRegion region) {
  return CollisionContactRegionToString(region);
}

inline bool InSideArea(const WorldModelObstacle& obstacle, bool left) {
  return left ? obstacle.region.ego_left_area
              : obstacle.region.ego_right_area;
}

inline bool InCutInArea(const WorldModelObstacle& obstacle, bool left) {
  return left ? obstacle.region.left_front_cut_in_area
              : obstacle.region.right_front_cut_in_area;
}

inline bool InVruNeighborhood(const WorldModelObstacle& obstacle) {
  const auto& region = obstacle.region;
  return region.front_driving_area || region.front_blind_area ||
         region.ego_left_area || region.ego_right_area ||
         region.ego_left_high_risk_area || region.ego_right_high_risk_area ||
         region.left_crossing_area || region.right_crossing_area ||
         region.left_front_cut_in_area || region.right_front_cut_in_area;
}

inline std::size_t RequiredFrames(std::size_t consecutive_frames) {
  return std::max<std::size_t>(1, consecutive_frames);
}

inline bool UpdateConsecutive(bool raw_hit, std::size_t required_frames,
                              std::size_t* consecutive_hit_frames) {
  if (consecutive_hit_frames == nullptr) {
    return false;
  }
  if (raw_hit) {
    ++(*consecutive_hit_frames);
  } else {
    *consecutive_hit_frames = 0;
  }
  return *consecutive_hit_frames >= required_frames;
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

inline RiskDirection DirectionFromRegion(const WorldModelObstacle& obstacle) {
  const auto& region = obstacle.region;
  const bool left = region.ego_left_high_risk_area || region.ego_left_area ||
                    region.left_crossing_area || region.left_front_cut_in_area;
  const bool right = region.ego_right_high_risk_area ||
                     region.ego_right_area || region.right_crossing_area ||
                     region.right_front_cut_in_area;
  if (left || right) {
    return DirectionFromSides(left, right);
  }
  if (region.ego_rear_area) {
    return RiskDirection::REAR;
  }
  return RiskDirection::FRONT;
}

inline const WorldModelObstacle* FindProcessedObstacle(
    const std::vector<WorldModelObstacle>& processed, uint32_t id) {
  for (const auto& obstacle : processed) {
    if (obstacle.id == id) {
      return &obstacle;
    }
  }
  return nullptr;
}

inline bool HasMeaningfulTtc(double ttc_sec) {
  return std::isfinite(ttc_sec) && ttc_sec >= 0.0 && ttc_sec < 1.0e8;
}

inline double ClassifiedTtcSec(const WorldModelObstacle* obstacle) {
  if (obstacle == nullptr) {
    return 1.0e9;
  }
  double ttc_sec = HasMeaningfulTtc(obstacle->ttc_sec) ? obstacle->ttc_sec
                                                       : 1.0e9;
  if (obstacle->collision_info.has_collision &&
      HasMeaningfulTtc(obstacle->collision_info.ttc_sec)) {
    ttc_sec = std::min(ttc_sec, obstacle->collision_info.ttc_sec);
  }
  return ttc_sec;
}

// Rear-fast-approach stays WARNING (constraint only: no brake, no
// left/right escape). Side squeeze / merging / side VRU floor at IMMINENT
// so SearchSpace can open a dodge-first box; brake remains allowed as
// fallback. Other classified hazards keep HMI at the detector latch and
// raise IMMINENT/CRITICAL from TTC or body overlap.
inline bool IsSideDodgeFirstHazard(RiskHazardClass hazard) {
  return hazard == RiskHazardClass::SIDE_SQUEEZE ||
         hazard == RiskHazardClass::SIDE_MERGING ||
         hazard == RiskHazardClass::SIDE_VRU;
}

inline RiskSeverity ClassifiedActionSeverity(
    RiskHazardClass hazard, const WorldModelObstacle* obstacle) {
  if (hazard == RiskHazardClass::REAR_FAST_APPROACH) {
    return RiskSeverity::WARNING;
  }
  constexpr double kImminentTtcSec = 1.5;
  constexpr double kCriticalTtcSec = 0.8;
  const double ttc_sec = ClassifiedTtcSec(obstacle);
  if (HasMeaningfulTtc(ttc_sec) && ttc_sec <= kCriticalTtcSec) {
    return RiskSeverity::CRITICAL;
  }
  if (IsSideDodgeFirstHazard(hazard)) {
    return RiskSeverity::IMMINENT;
  }
  if (HasMeaningfulTtc(ttc_sec) && ttc_sec <= kImminentTtcSec) {
    return RiskSeverity::IMMINENT;
  }
  if (obstacle != nullptr && obstacle->collision_info.has_collision) {
    return RiskSeverity::IMMINENT;
  }
  return RiskSeverity::WARNING;
}

inline void FillClassifiedMetrics(const WorldModelObstacle& obstacle,
                                  RiskEvidence* evidence) {
  if (evidence == nullptr) {
    return;
  }
  evidence->target_id = std::to_string(obstacle.id);
  evidence->ttc_sec = obstacle.ttc_sec;
  if (obstacle.collision_info.has_collision &&
      std::isfinite(obstacle.collision_info.ttc_sec) &&
      obstacle.collision_info.ttc_sec < 1.0e8) {
    evidence->ttc_sec = obstacle.collision_info.ttc_sec;
    evidence->time_to_overlap_sec = obstacle.collision_info.ttc_sec;
  }
  evidence->longitudinal_distance_m = obstacle.sl_coordinate.SL_s;
  evidence->lateral_distance_m = std::fabs(obstacle.sl_coordinate.SL_l);
  evidence->center_distance_m = std::hypot(obstacle.x, obstacle.y);
  double confidence = obstacle.confidence;
  if (confidence > 1.0) {
    confidence *= 0.01;
  }
  evidence->confidence = confidence > 0.0 ? confidence : 0.8;
}

inline void AppendClassifiedEvidence(
    RiskLedger* ledger, RiskHazardClass hazard, const char* reason,
    RiskDirection direction, bool forbid_left, bool forbid_right,
    bool allow_brake, const WorldModelObstacle* obstacle) {
  if (ledger == nullptr) {
    return;
  }
  RiskEvidence evidence;
  evidence.source = RiskSource::CLASSIFIED;
  evidence.severity = ClassifiedActionSeverity(hazard, obstacle);
  evidence.hazard_class = hazard;
  evidence.direction = direction;
  evidence.forbid_left = forbid_left;
  evidence.forbid_right = forbid_right;
  evidence.allow_brake = allow_brake;
  evidence.reason = reason == nullptr ? "" : reason;
  if (obstacle != nullptr) {
    FillClassifiedMetrics(*obstacle, &evidence);
  }
  ledger->AddEvidence(evidence);
}

}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_
