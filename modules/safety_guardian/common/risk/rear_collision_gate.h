/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_REAR_COLLISION_GATE_H_
#define SAFETY_GUARDIAN_COMMON_RISK_REAR_COLLISION_GATE_H_

#include <initializer_list>
#include <string>

#include "common/risk/risk_evidence.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace rear_collision {

inline bool IsRearCollision(const WorldModelObstacle::CollisionInfo& collision) {
  return collision.has_collision &&
         (collision.contact_region == CollisionContactRegion::REAR ||
          collision.contact_region == CollisionContactRegion::REAR_LEFT ||
          collision.contact_region == CollisionContactRegion::REAR_RIGHT);
}

inline bool IsRearCollision(const WorldModelObstacle& obstacle) {
  return IsRearCollision(obstacle.collision_info);
}

// Resolve the current target, including observer-held evidence. A processed
// target takes precedence over the raw input with the same ID.
inline bool IsRearCollisionEvidence(const WorldModel& world,
                                    const RiskEvidence& evidence) {
  if (!IsObstacleRiskType(evidence.type)) return false;
  uint32_t id = 0;
  std::string target_id;
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    id = collision->obstacle_id;
    target_id = collision->target_id;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence.details)) {
    id = near->obstacle_id;
    target_id = near->target_id;
  } else {
    return false;
  }
  if (evidence.type == RiskType::OCC_BODY_COLLISION) {
    for (const auto& polygon : world.QueryProcessedOccPolygons()) {
      if (polygon.has_occ_source_index &&
          target_id == "occ_polygon:" +
                           std::to_string(polygon.occ_source_index)) {
        return IsRearCollision(polygon.collision_info);
      }
    }
    return false;
  }
  for (const auto* obstacles : {&world.QueryProcessedPredictionObstacles(),
                                &world.QueryPredictionObstacles()}) {
    for (const auto& obstacle : *obstacles) {
      if (obstacle.id == id ||
          (obstacle.is_platoon_lead && !target_id.empty() &&
           obstacle.platoon_target_id == target_id)) {
        return IsRearCollision(obstacle);
      }
    }
  }
  return false;
}

}  // namespace rear_collision
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_REAR_COLLISION_GATE_H_
