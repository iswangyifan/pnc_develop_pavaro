/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_GEOMETRY_COLLISION_QUERY_ENGINE_H_
#define SAFETY_GUARDIAN_GEOMETRY_COLLISION_QUERY_ENGINE_H_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

struct CollisionQueryVehicleShape {
  std::string label;
  std::string body = "TRACTOR";
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 3.0;
  double ego_rear_offset_m = 1.0;
  double lateral_buffer_m = 0.0;
};

struct CollisionQueryTrailerGeometry {
  bool enabled = false;
  double tractor_rear_axle_to_hitch_m = 0.0;
  double hitch_to_trailer_axle_m = 0.0;
  double trailer_front_offset_m = 0.0;
  double trailer_rear_offset_m = 0.0;
  double trailer_half_width_m = 0.0;
};

struct CollisionQueryObject {
  std::string id;
  std::size_t index = 0;
  geometry::Polygon2D polygon;
  // Non-owning frame-local selected trajectory; null for independent OCC.
  const WorldModelObstacle::PredictionTrajectory* selected_trajectory = nullptr;
  double prediction_half_length_m = 0.0;
  double prediction_half_width_m = 0.0;
  bool has_velocity = false;
  double vx = 0.0;
  double vy = 0.0;
  bool has_acceleration = false;
  double ax = 0.0;
  double ay = 0.0;
};

struct CollisionQueryPathOptions {
  double max_consider_path_s_m = std::numeric_limits<double>::infinity();
  // Positive values clip the query to relative_time >= this. Zero preserves
  // the existing query start, including any negative-time input points.
  double min_consider_time_sec = 0.0;
  // Finite and >= 0 clips the query to relative_time <= this. NaN / inf / <0
  // leaves the timed path uncapped (still subject to max_consider_path_s_m).
  double max_consider_time_sec = std::numeric_limits<double>::infinity();
  int lateral_shift_direction = 0;
  double lateral_shift_m = 0.0;
  double lateral_shift_ramp_s = 0.0;
  double broad_phase_expansion_m = 0.0;
  double max_duration_ms = 0.0;
  bool stop_on_first_overlap = false;
  int max_refine_iterations = 0;
  int contact_region_refine_iterations = 2;
};

struct CollisionQueryPolygonSample {
  geometry::Polygon2D polygon;
  double path_s_begin = 0.0;
  double path_s_end = 0.0;
  double time_begin = 0.0;
  double time_end = 0.0;
};

constexpr uint8_t kEgoOverlapFaceFront = 1u << 0;
constexpr uint8_t kEgoOverlapFaceRear = 1u << 1;
constexpr uint8_t kEgoOverlapFaceLeft = 1u << 2;
constexpr uint8_t kEgoOverlapFaceRight = 1u << 3;

struct CollisionContactDetail {
  bool valid = false;
  double time_sec = std::numeric_limits<double>::infinity();
  double path_s = std::numeric_limits<double>::infinity();
  geometry::Point2D point;
  geometry::Point2D ego_reference;
  double ego_heading = 0.0;
  geometry::Point2D object_center;
  CollisionContactRegion region = CollisionContactRegion::UNKNOWN;
  uint8_t overlap_face_mask = 0;
  std::string body = "TRACTOR";
  bool articulation_angle_valid = false;
  double articulation_angle_rad = 0.0;
};

struct CollisionQueryContact {
  bool valid = false;
  bool overlap = false;
  std::string object_id;
  std::size_t object_index = 0;
  double clearance_m = std::numeric_limits<double>::infinity();
  double path_s_begin = 0.0;
  double path_s_end = 0.0;
  double time_begin = 0.0;
  double time_end = 0.0;
  geometry::Point2D ego_begin;
  geometry::Point2D ego_end;
  geometry::Point2D object_center;
  bool object_dynamic = false;
  bool object_has_velocity = false;
  double object_vx = 0.0;
  double object_vy = 0.0;
  geometry::Polygon2D ego_polygon;
  geometry::Polygon2D object_polygon;
  CollisionContactDetail contact_detail;
};

struct CollisionQueryShapeResult {
  std::string label;
  bool evaluated = false;
  bool has_overlap = false;
  double min_clearance_m = std::numeric_limits<double>::infinity();
  uint64_t precise_distance_count = 0;
  double precise_distance_ms = 0.0;
  // Earliest sampled overlap. Polygon-sample queries use this to bracket the
  // first contact without changing the existing closest-contact semantics.
  CollisionQueryContact first_overlap;
  CollisionQueryContact closest;
};

struct CollisionQueryShapeDistance {
  std::string label;
  double clearance_m = std::numeric_limits<double>::infinity();
  CollisionContactDetail contact_detail;
};

struct CollisionQueryPairResult {
  bool valid = false;
  std::string object_id;
  std::size_t object_index = 0;
  double path_s_begin = 0.0;
  double path_s_end = 0.0;
  double time_begin = 0.0;
  double time_end = 0.0;
  geometry::Point2D ego_begin;
  geometry::Point2D ego_end;
  geometry::Point2D object_center;
  bool object_dynamic = false;
  bool object_has_velocity = false;
  double object_vx = 0.0;
  double object_vy = 0.0;
  std::vector<CollisionQueryShapeDistance> shape_distances;
};

struct CollisionQueryStats {
  uint64_t checked_segment_count = 0;
  uint64_t checked_pair_count = 0;
  uint64_t swept_polygon_count = 0;
  double swept_polygon_build_ms = 0.0;
  double object_projection_ms = 0.0;
  double precise_distance_ms = 0.0;
};

struct CollisionQueryResult {
  bool evaluated = false;
  bool timed_out = false;
  CollisionQueryStats stats;
  std::vector<CollisionQueryShapeResult> shapes;
  std::vector<CollisionQueryPairResult> pairs;

  const CollisionQueryShapeResult* FindShape(
      const std::string& label) const;
};

bool IsUsableCollisionTrajectoryPoint(
    const WorldModelTrajectoryPoint& point);

double DefaultCollisionQueryShiftRampS(double lateral_shift_m);

std::vector<WorldModelTrajectoryPoint> BuildTrailerCollisionTrajectory(
    const std::vector<WorldModelTrajectoryPoint>& tractor_trajectory,
    const CollisionQueryTrailerGeometry& geometry);

geometry::Polygon2D BuildCollisionSweptVehiclePolygon(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end,
    const CollisionQueryVehicleShape& shape,
    const CollisionQueryPathOptions& options);

geometry::Polygon2D ProjectCollisionObjectPolygon(
    const CollisionQueryObject& object,
    double time_sec);

geometry::Point2D CollisionPolygonCenter(
    const geometry::Polygon2D& polygon);

const char* CollisionContactRegionToString(CollisionContactRegion region);

const char* EgoCollisionTrajectorySourceToString(
    EgoCollisionTrajectorySource source);

CollisionContactDetail DescribeCollisionContact(
    const geometry::Polygon2D& ego_polygon,
    const geometry::Polygon2D& object_polygon,
    const geometry::Point2D& ego_reference,
    double ego_heading,
    const CollisionQueryVehicleShape& shape,
    double time_sec,
    double path_s);

// Classify contact_region from a clear-to-overlap bracket.  Two bisections
// tighten the hit pose.  No left/right contact at the hit pose means FRONT or
// REAR.  If a side is touched, the obstacle edges that touch that side at the
// hit pose are projected onto the same ego side at the last clear pose: on
// the segment → that side; ahead → FRONT; behind → REAR.
bool RefineContactRegion(
    const CollisionContactDetail& clear_contact,
    const CollisionContactDetail& hit_contact,
    const geometry::Polygon2D& clear_object_polygon,
    const geometry::Polygon2D& hit_object_polygon,
    const CollisionQueryVehicleShape& shape,
    CollisionContactDetail* annotated_hit_contact,
    int refine_iterations = 2);

CollisionQueryResult QueryPathCollision(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<CollisionQueryObject>& objects,
    const std::vector<CollisionQueryVehicleShape>& shapes,
    const CollisionQueryPathOptions& options);

CollisionQueryResult QueryPolygonSamplesCollision(
    const std::vector<CollisionQueryPolygonSample>& samples,
    const std::vector<CollisionQueryObject>& objects,
    const std::string& shape_label,
    double broad_phase_expansion_m,
    bool stop_on_first_overlap);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_GEOMETRY_COLLISION_QUERY_ENGINE_H_
