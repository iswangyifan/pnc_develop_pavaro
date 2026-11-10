/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_

#include <string>
#include <vector>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {

// Ego-centric spatial region map used to classify nearby obstacles.
// Polygons are in the vehicle / loc frame (EgoState::loc_*).
// Region polygons may overlap (side / high-risk / blind / driving). Obstacle
// classification treats ego_body as exclusive: a tractor/trailer overlap is
// not tagged as any other region.
struct EgoRegionMap {
  bool HasBody() const {
    return !tractor_polygon.empty() || !trailer_polygon.empty();
  }

  bool valid = false;
  std::string invalid_reason;

  // Exact ego body: tractor always; trailer when hitch/trailer data is fresh.
  geometry::Polygon2D tractor_polygon;
  geometry::Polygon2D trailer_polygon;
  bool has_trailer = false;
  double articulation_angle_rad = 0.0;
  bool articulation_angle_valid = false;

  geometry::Polygon2D front_blind_area;
  geometry::Polygon2D front_driving_area;
  // Tractor-only: history corridor from the tractor pose. With trailer: near
  // edge is the trailer tail (trailer heading), not the tractor origin.
  geometry::Polygon2D ego_rear_area;
  // Side / high-risk: one convex strip per rigid body (tractor, optional
  // trailer). Kept as separate parts so the hitch bay stays open (concave)
  // without a self-intersecting joined ring. Classification ORs the parts.
  std::vector<geometry::Polygon2D> ego_left_area;
  std::vector<geometry::Polygon2D> ego_right_area;
  std::vector<geometry::Polygon2D> ego_left_high_risk_area;
  std::vector<geometry::Polygon2D> ego_right_high_risk_area;
  // Crossing: short path segments as convex hulls (OR'd). Avoids the
  // constant-width ribbon self-intersecting into a bowtie on tight curves.
  std::vector<geometry::Polygon2D> left_crossing_area;
  std::vector<geometry::Polygon2D> right_crossing_area;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_
