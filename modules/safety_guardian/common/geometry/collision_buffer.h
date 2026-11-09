/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_GEOMETRY_COLLISION_BUFFER_H_
#define SAFETY_GUARDIAN_GEOMETRY_COLLISION_BUFFER_H_

#include <algorithm>
#include <cmath>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {

inline double CollisionBufferOrZero(double buffer_m) {
  return std::isfinite(buffer_m) ? std::max(0.0, buffer_m) : 0.0;
}

inline void AddCollisionBufferToExtents(double buffer_m, double* front_m,
                                        double* rear_m, double* half_width_m) {
  const double buffer = CollisionBufferOrZero(buffer_m);
  if (front_m != nullptr) {
    *front_m = std::max(0.0, *front_m) + buffer;
  }
  if (rear_m != nullptr) {
    *rear_m = std::max(0.0, *rear_m) + buffer;
  }
  if (half_width_m != nullptr) {
    *half_width_m = std::max(0.0, *half_width_m) + buffer;
  }
}

inline CollisionQueryVehicleShape MakeCollisionTractorShape(
    const EgoGeometryConfig& ego_geometry, const std::string& label) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRACTOR";
  shape.ego_front_offset_m = std::max(0.0, ego_geometry.ego_front_offset_m);
  shape.ego_rear_offset_m = std::max(0.0, ego_geometry.ego_rear_offset_m);
  shape.ego_half_width_m = std::max(0.0, ego_geometry.ego_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m,
                              &shape.ego_front_offset_m,
                              &shape.ego_rear_offset_m,
                              &shape.ego_half_width_m);
  shape.lateral_buffer_m = 0.0;
  return shape;
}

// Side-mirror collision shape: body tag MIRROR so contact_body reports mirror
// hits separately from TRACTOR. Extents stay tractor-sized for region
// classification (LEFT/RIGHT relative to the tractor frame).
inline CollisionQueryVehicleShape MakeCollisionMirrorShape(
    const EgoGeometryConfig& ego_geometry, const std::string& label) {
  CollisionQueryVehicleShape shape =
      MakeCollisionTractorShape(ego_geometry, label);
  shape.body = "MIRROR";
  return shape;
}

inline CollisionQueryVehicleShape MakeCollisionTrailerShape(
    const TrailerCollisionConfig& trailer,
    const EgoGeometryConfig& ego_geometry, const std::string& label) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRAILER";
  shape.ego_front_offset_m = std::max(0.0, trailer.trailer_front_offset_m);
  shape.ego_rear_offset_m = std::max(0.0, trailer.trailer_rear_offset_m);
  shape.ego_half_width_m = std::max(0.0, trailer.trailer_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m,
                              &shape.ego_front_offset_m,
                              &shape.ego_rear_offset_m,
                              &shape.ego_half_width_m);
  shape.lateral_buffer_m = 0.0;
  return shape;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_GEOMETRY_COLLISION_BUFFER_H_
