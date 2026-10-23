/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/collision_query_engine.h"
#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using SteadyClock = std::chrono::steady_clock;

struct Bounds2D {
  bool valid = false;
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
};

double ElapsedMs(const SteadyClock::time_point& start) {
  return std::chrono::duration<double, std::milli>(SteadyClock::now() - start)
      .count();
}

void IncludePoint(const geom::Point2D& point, Bounds2D* bounds) {
  if (bounds == nullptr || !geom::IsFinitePoint(point)) {
    return;
  }
  bounds->valid = true;
  bounds->min_x = std::min(bounds->min_x, point.x);
  bounds->max_x = std::max(bounds->max_x, point.x);
  bounds->min_y = std::min(bounds->min_y, point.y);
  bounds->max_y = std::max(bounds->max_y, point.y);
}

Bounds2D ComputeBounds(const geom::Polygon2D& polygon) {
  Bounds2D bounds;
  for (const auto& point : polygon) {
    IncludePoint(point, &bounds);
  }
  return bounds;
}

bool BoundsOverlap(const Bounds2D& lhs, const Bounds2D& rhs,
                   double expansion_m) {
  if (!lhs.valid || !rhs.valid) {
    return false;
  }
  const double expansion = std::max(0.0, expansion_m);
  return lhs.min_x - expansion <= rhs.max_x &&
         lhs.max_x + expansion >= rhs.min_x &&
         lhs.min_y - expansion <= rhs.max_y &&
         lhs.max_y + expansion >= rhs.min_y;
}

geom::Point2D ToPoint(const WorldModelTrajectoryPoint& point) {
  return geom::Point2D{point.x, point.y};
}

bool SegmentTouchesPathWindow(const WorldModelTrajectoryPoint& start,
                              const WorldModelTrajectoryPoint& end,
                              double max_consider_path_s_m) {
  return std::max(start.s, end.s) >= 0.0 &&
         std::min(start.s, end.s) <= max_consider_path_s_m;
}

bool TimeWindowEnabled(double max_consider_time_sec) {
  return std::isfinite(max_consider_time_sec) && max_consider_time_sec >= 0.0;
}

bool PointAfterQueryStart(const WorldModelTrajectoryPoint& point,
                          double min_consider_time_sec) {
  return !std::isfinite(min_consider_time_sec) ||
         min_consider_time_sec <= 0.0 ||
         !geom::IsFinite(point.relative_time) ||
         point.relative_time + geom::kEpsilon >= min_consider_time_sec;
}

bool PointInsideTimeWindow(const WorldModelTrajectoryPoint& point,
                           double max_consider_time_sec) {
  if (!TimeWindowEnabled(max_consider_time_sec)) {
    return true;
  }
  if (!geom::IsFinite(point.relative_time)) {
    return true;
  }
  return point.relative_time <= max_consider_time_sec + geom::kEpsilon;
}

bool SegmentTouchesTimeWindow(const WorldModelTrajectoryPoint& start,
                              const WorldModelTrajectoryPoint& end,
                              double max_consider_time_sec) {
  if (!TimeWindowEnabled(max_consider_time_sec)) {
    return true;
  }
  if (!geom::IsFinite(start.relative_time) ||
      !geom::IsFinite(end.relative_time)) {
    return true;
  }
  return std::min(start.relative_time, end.relative_time) <=
         max_consider_time_sec + geom::kEpsilon;
}

bool BuildSegmentDirection(const WorldModelTrajectoryPoint& start,
                           const WorldModelTrajectoryPoint& end,
                           geom::Point2D* direction) {
  if (direction == nullptr) {
    return false;
  }
  const geom::Point2D start_point = ToPoint(start);
  const geom::Point2D end_point = ToPoint(end);
  const double dx = end_point.x - start_point.x;
  const double dy = end_point.y - start_point.y;
  const double length = std::hypot(dx, dy);
  if (length > geom::kEpsilon) {
    direction->x = dx / length;
    direction->y = dy / length;
    return true;
  }
  if (geom::IsFinite(start.theta)) {
    direction->x = std::cos(start.theta);
    direction->y = std::sin(start.theta);
    return true;
  }
  if (geom::IsFinite(end.theta)) {
    direction->x = std::cos(end.theta);
    direction->y = std::sin(end.theta);
    return true;
  }
  return false;
}

double SmoothStep(double value) {
  const double t = geom::Clamp(value, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

double SignedLateralShiftAtS(double path_s,
                             const CollisionQueryPathOptions& options) {
  if (options.lateral_shift_direction == 0 ||
      options.lateral_shift_m <= geom::kEpsilon) {
    return 0.0;
  }
  const double ramp_s =
      options.lateral_shift_ramp_s > geom::kEpsilon
          ? options.lateral_shift_ramp_s
          : DefaultCollisionQueryShiftRampS(options.lateral_shift_m);
  return static_cast<double>(options.lateral_shift_direction) *
         std::max(0.0, options.lateral_shift_m) *
         SmoothStep(std::max(0.0, path_s) / std::max(ramp_s, geom::kEpsilon));
}

WorldModelTrajectoryPoint ShiftPoint(const WorldModelTrajectoryPoint& point,
                                     const geom::Point2D& direction,
                                     const CollisionQueryPathOptions& options) {
  WorldModelTrajectoryPoint shifted = point;
  const geom::Point2D normal{-direction.y, direction.x};
  const double shift_m = SignedLateralShiftAtS(point.s, options);
  shifted.x += normal.x * shift_m;
  shifted.y += normal.y * shift_m;
  return shifted;
}

bool IsDynamicObject(const CollisionQueryObject& object) {
  if (object.selected_trajectory != nullptr) return true;
  const bool moving_v =
      object.has_velocity && std::hypot(object.vx, object.vy) > 0.2;
  const bool moving_a =
      object.has_acceleration && std::hypot(object.ax, object.ay) > 0.2;
  return moving_v || moving_a;
}

bool IsBetterContact(double distance_m,
                     const CollisionQueryShapeResult& selected) {
  if (!selected.closest.valid) {
    return true;
  }
  return distance_m < selected.min_clearance_m;
}

geom::Point2D InterpolatePoint(const geom::Point2D& start,
                               const geom::Point2D& end,
                               double ratio) {
  return geom::Point2D{start.x + (end.x - start.x) * ratio,
                       start.y + (end.y - start.y) * ratio};
}

double InterpolateHeading(double start, double end, double ratio) {
  if (!geom::IsFinite(start)) {
    return end;
  }
  if (!geom::IsFinite(end)) {
    return start;
  }
  return start + geom::NormalizeAngle(end - start) * ratio;
}

WorldModelTrajectoryPoint InterpolateTrajectoryPoint(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end, double ratio) {
  WorldModelTrajectoryPoint point = start;
  point.x = start.x + (end.x - start.x) * ratio;
  point.y = start.y + (end.y - start.y) * ratio;
  point.s = start.s + (end.s - start.s) * ratio;
  point.relative_time =
      start.relative_time + (end.relative_time - start.relative_time) * ratio;
  if (geom::IsFinite(start.theta) || geom::IsFinite(end.theta)) {
    point.theta = InterpolateHeading(start.theta, end.theta, ratio);
  }
  if (geom::IsFinite(start.v) && geom::IsFinite(end.v)) {
    point.v = start.v + (end.v - start.v) * ratio;
  }
  if (start.articulation_angle_valid && end.articulation_angle_valid) {
    point.articulation_angle_rad = InterpolateHeading(
        start.articulation_angle_rad, end.articulation_angle_rad, ratio);
    point.articulation_angle_valid = true;
  }
  return point;
}

WorldModelTrajectoryPoint ClipSegmentEndToTime(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end, double max_consider_time_sec) {
  if (!TimeWindowEnabled(max_consider_time_sec) ||
      !geom::IsFinite(start.relative_time) ||
      !geom::IsFinite(end.relative_time) ||
      end.relative_time <= max_consider_time_sec + geom::kEpsilon) {
    return end;
  }
  const double dt = end.relative_time - start.relative_time;
  if (std::fabs(dt) <= geom::kEpsilon) {
    return start;
  }
  const double ratio =
      geom::Clamp((max_consider_time_sec - start.relative_time) / dt, 0.0, 1.0);
  return InterpolateTrajectoryPoint(start, end, ratio);
}

WorldModelTrajectoryPoint ClipSegmentStartToTime(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end, double min_consider_time_sec) {
  if (PointAfterQueryStart(start, min_consider_time_sec) ||
      !geom::IsFinite(end.relative_time)) {
    return start;
  }
  const double dt = end.relative_time - start.relative_time;
  if (dt <= geom::kEpsilon) {
    return start;
  }
  const double ratio =
      geom::Clamp((min_consider_time_sec - start.relative_time) / dt, 0.0, 1.0);
  return InterpolateTrajectoryPoint(start, end, ratio);
}

geom::Point2D ClosestPointOnSegment(const geom::Point2D& point,
                                    const geom::Point2D& start,
                                    const geom::Point2D& end) {
  const double length_sq = geom::SquaredDistance(start, end);
  if (length_sq <= geom::kEpsilon) {
    return start;
  }
  const double ratio = geom::Clamp(
      ((point.x - start.x) * (end.x - start.x) +
       (point.y - start.y) * (end.y - start.y)) /
          length_sq,
      0.0, 1.0);
  return InterpolatePoint(start, end, ratio);
}

bool SegmentIntersectionPoint(const geom::Point2D& a0,
                              const geom::Point2D& a1,
                              const geom::Point2D& b0,
                              const geom::Point2D& b1,
                              geom::Point2D* intersection) {
  if (intersection == nullptr || !geom::SegmentsIntersect(a0, a1, b0, b1)) {
    return false;
  }
  const double ax = a1.x - a0.x;
  const double ay = a1.y - a0.y;
  const double bx = b1.x - b0.x;
  const double by = b1.y - b0.y;
  const double denominator = ax * by - ay * bx;
  if (std::fabs(denominator) > geom::kEpsilon) {
    const double dx = b0.x - a0.x;
    const double dy = b0.y - a0.y;
    const double ratio = (dx * by - dy * bx) / denominator;
    *intersection = geom::Point2D{a0.x + ratio * ax, a0.y + ratio * ay};
    return true;
  }
  if (geom::IsPointOnSegment(a0, b0, b1)) {
    *intersection = a0;
  } else if (geom::IsPointOnSegment(a1, b0, b1)) {
    *intersection = a1;
  } else if (geom::IsPointOnSegment(b0, a0, a1)) {
    *intersection = b0;
  } else {
    *intersection = b1;
  }
  return true;
}

geom::Point2D RepresentativeContactPoint(
    const geom::Polygon2D& ego_polygon,
    const geom::Polygon2D& object_polygon) {
  std::vector<geom::Point2D> candidates;
  if (ego_polygon.size() >= 2 && object_polygon.size() >= 2) {
    const std::size_t ego_edge_count =
        ego_polygon.size() == 2 ? 1 : ego_polygon.size();
    const std::size_t object_edge_count =
        object_polygon.size() == 2 ? 1 : object_polygon.size();
    for (std::size_t i = 0; i < ego_edge_count; ++i) {
      const auto& ego_begin = ego_polygon[i];
      const auto& ego_end = ego_polygon[(i + 1) % ego_polygon.size()];
      for (std::size_t j = 0; j < object_edge_count; ++j) {
        geom::Point2D intersection;
        if (SegmentIntersectionPoint(
                ego_begin, ego_end, object_polygon[j],
                object_polygon[(j + 1) % object_polygon.size()],
                &intersection)) {
          candidates.emplace_back(intersection);
        }
      }
    }
  }
  for (const auto& point : ego_polygon) {
    if (geom::IsPointInsidePolygon(point, object_polygon)) {
      candidates.emplace_back(point);
    }
  }
  for (const auto& point : object_polygon) {
    if (geom::IsPointInsidePolygon(point, ego_polygon)) {
      candidates.emplace_back(point);
    }
  }
  if (!candidates.empty()) {
    return CollisionPolygonCenter(candidates);
  }

  double best_distance_sq = std::numeric_limits<double>::infinity();
  geom::Point2D best_ego;
  geom::Point2D best_object;
  const auto consider =
      [&best_distance_sq, &best_ego, &best_object](
          const geom::Point2D& ego_point,
          const geom::Point2D& object_point) {
        const double distance_sq =
            geom::SquaredDistance(ego_point, object_point);
        if (distance_sq < best_distance_sq) {
          best_distance_sq = distance_sq;
          best_ego = ego_point;
          best_object = object_point;
        }
      };
  if (ego_polygon.size() >= 2) {
    const std::size_t edge_count =
        ego_polygon.size() == 2 ? 1 : ego_polygon.size();
    for (const auto& point : object_polygon) {
      for (std::size_t i = 0; i < edge_count; ++i) {
        const auto projection = ClosestPointOnSegment(
            point, ego_polygon[i], ego_polygon[(i + 1) % ego_polygon.size()]);
        consider(projection, point);
      }
    }
  }
  if (object_polygon.size() >= 2) {
    const std::size_t edge_count =
        object_polygon.size() == 2 ? 1 : object_polygon.size();
    for (const auto& point : ego_polygon) {
      for (std::size_t i = 0; i < edge_count; ++i) {
        const auto projection = ClosestPointOnSegment(
            point, object_polygon[i],
            object_polygon[(i + 1) % object_polygon.size()]);
        consider(point, projection);
      }
    }
  }
  if (std::isfinite(best_distance_sq)) {
    return geom::Point2D{0.5 * (best_ego.x + best_object.x),
                         0.5 * (best_ego.y + best_object.y)};
  }
  return CollisionPolygonCenter(ego_polygon);
}

bool PolygonTouchesSegment(const geom::Polygon2D& polygon,
                           const geom::Point2D& start,
                           const geom::Point2D& end) {
  return geom::DistanceSegmentToPolygon(start, end, polygon) <= geom::kEpsilon;
}

CollisionContactRegion ClassifyContactRegionByNearestFace(
    const geom::Point2D& contact_point,
    const geom::Point2D& ego_reference,
    double ego_heading,
    const CollisionQueryVehicleShape& shape) {
  const double dx = contact_point.x - ego_reference.x;
  const double dy = contact_point.y - ego_reference.y;
  const double cos_heading = std::cos(ego_heading);
  const double sin_heading = std::sin(ego_heading);
  const double local_x = dx * cos_heading + dy * sin_heading;
  const double local_y = -dx * sin_heading + dy * cos_heading;
  const double half_width =
      std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m);
  const double front_gap =
      std::fabs(std::max(0.0, shape.ego_front_offset_m) - local_x);
  const double rear_gap =
      std::fabs(local_x + std::max(0.0, shape.ego_rear_offset_m));
  const double left_gap = std::fabs(half_width - local_y);
  const double right_gap = std::fabs(local_y + half_width);
  const double longitudinal_gap = std::min(front_gap, rear_gap);
  const double lateral_gap = std::min(left_gap, right_gap);
  constexpr double kCornerToleranceM = 0.15;
  if (std::fabs(longitudinal_gap - lateral_gap) <= kCornerToleranceM) {
    if (front_gap <= rear_gap) {
      return left_gap <= right_gap ? CollisionContactRegion::FRONT_LEFT
                                   : CollisionContactRegion::FRONT_RIGHT;
    }
    return left_gap <= right_gap ? CollisionContactRegion::REAR_LEFT
                                 : CollisionContactRegion::REAR_RIGHT;
  }
  if (longitudinal_gap < lateral_gap) {
    return front_gap <= rear_gap ? CollisionContactRegion::FRONT
                                 : CollisionContactRegion::REAR;
  }
  return left_gap <= right_gap ? CollisionContactRegion::LEFT
                               : CollisionContactRegion::RIGHT;
}

CollisionContactRegion CombineContactFaces(
    bool hit_front, bool hit_rear, bool hit_left, bool hit_right,
    CollisionContactRegion fallback) {
  const bool unique_lon = hit_front != hit_rear;
  const bool unique_lat = hit_left != hit_right;
  if (unique_lon && unique_lat) {
    if (hit_front) {
      return hit_left ? CollisionContactRegion::FRONT_LEFT
                      : CollisionContactRegion::FRONT_RIGHT;
    }
    return hit_left ? CollisionContactRegion::REAR_LEFT
                    : CollisionContactRegion::REAR_RIGHT;
  }
  if (unique_lon) {
    return hit_front ? CollisionContactRegion::FRONT
                     : CollisionContactRegion::REAR;
  }
  if (unique_lat) {
    return hit_left ? CollisionContactRegion::LEFT
                    : CollisionContactRegion::RIGHT;
  }
  return fallback;
}


enum class EgoContactFace { kFront, kRear, kLeft, kRight };

struct LocalPolygonBounds {
  bool valid = false;
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
};

LocalPolygonBounds ComputeLocalPolygonBounds(
    const geom::Polygon2D& polygon, const geom::Point2D& ego_reference,
    double ego_heading) {
  LocalPolygonBounds bounds;
  const double cosine = std::cos(ego_heading);
  const double sine = std::sin(ego_heading);
  for (const auto& point : polygon) {
    if (!geom::IsFinitePoint(point)) {
      continue;
    }
    const double dx = point.x - ego_reference.x;
    const double dy = point.y - ego_reference.y;
    const double local_x = dx * cosine + dy * sine;
    const double local_y = -dx * sine + dy * cosine;
    bounds.valid = true;
    bounds.min_x = std::min(bounds.min_x, local_x);
    bounds.max_x = std::max(bounds.max_x, local_x);
    bounds.min_y = std::min(bounds.min_y, local_y);
    bounds.max_y = std::max(bounds.max_y, local_y);
  }
  return bounds;
}

geom::Point2D LocalToWorld(const geom::Point2D& reference, double heading,
                           const geom::Point2D& local_point) {
  const double cosine = std::cos(heading);
  const double sine = std::sin(heading);
  return geom::Point2D{reference.x + cosine * local_point.x -
                           sine * local_point.y,
                       reference.y + sine * local_point.x +
                           cosine * local_point.y};
}

geom::Point2D ContactPointOnFace(EgoContactFace face,
                                 const LocalPolygonBounds& bounds,
                                 const CollisionQueryVehicleShape& shape) {
  const double front = std::max(0.0, shape.ego_front_offset_m);
  const double rear = std::max(0.0, shape.ego_rear_offset_m);
  const double half_width =
      std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m);
  geom::Point2D point;
  if (face == EgoContactFace::kFront || face == EgoContactFace::kRear) {
    point.x = face == EgoContactFace::kFront ? front : -rear;
    const double lower = std::max(-half_width, bounds.min_y);
    const double upper = std::min(half_width, bounds.max_y);
    point.y = lower <= upper
                  ? 0.5 * (lower + upper)
                  : geom::Clamp(0.5 * (bounds.min_y + bounds.max_y),
                                -half_width, half_width);
  } else {
    point.y = face == EgoContactFace::kLeft ? half_width : -half_width;
    const double lower = std::max(-rear, bounds.min_x);
    const double upper = std::min(front, bounds.max_x);
    point.x = lower <= upper
                  ? 0.5 * (lower + upper)
                  : geom::Clamp(0.5 * (bounds.min_x + bounds.max_x),
                                -rear, front);
  }
  return point;
}

geom::Point2D WorldToLocal(const geom::Point2D& reference, double heading,
                           const geom::Point2D& world_point) {
  const double dx = world_point.x - reference.x;
  const double dy = world_point.y - reference.y;
  const double cosine = std::cos(heading);
  const double sine = std::sin(heading);
  return geom::Point2D{dx * cosine + dy * sine, -dx * sine + dy * cosine};
}

geom::Polygon2D InterpolatePolygon(const geom::Polygon2D& start,
                                   const geom::Polygon2D& end, double ratio) {
  geom::Polygon2D result;
  if (start.size() != end.size() || start.empty()) {
    return ratio < 0.5 ? start : end;
  }
  result.reserve(start.size());
  const double t = geom::Clamp(ratio, 0.0, 1.0);
  for (std::size_t i = 0; i < start.size(); ++i) {
    result.push_back(InterpolatePoint(start[i], end[i], t));
  }
  return result;
}

geom::Polygon2D BuildEgoBox(const geom::Point2D& reference, double heading,
                            const CollisionQueryVehicleShape& shape) {
  return geom::BuildVehicleBoxFromReference(
      reference, heading, std::max(0.0, shape.ego_front_offset_m),
      std::max(0.0, shape.ego_rear_offset_m),
      std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m));
}

struct EgoFaceHits {
  bool front = false;
  bool rear = false;
  bool left = false;
  bool right = false;
};

EgoFaceHits ComputeEgoFaceHits(const geom::Polygon2D& object_polygon,
                               const geom::Polygon2D& ego_box) {
  EgoFaceHits hits;
  if (ego_box.size() != 4 || object_polygon.empty()) {
    return hits;
  }
  hits.front = PolygonTouchesSegment(object_polygon, ego_box[0], ego_box[1]);
  hits.right = PolygonTouchesSegment(object_polygon, ego_box[1], ego_box[2]);
  hits.rear = PolygonTouchesSegment(object_polygon, ego_box[2], ego_box[3]);
  hits.left = PolygonTouchesSegment(object_polygon, ego_box[3], ego_box[0]);
  return hits;
}

LocalPolygonBounds ComputeFaceContactBounds(
    const geom::Polygon2D& object_polygon,
    const CollisionContactDetail& contact, EgoContactFace face,
    const CollisionQueryVehicleShape& shape) {
  const double front = std::max(0.0, shape.ego_front_offset_m);
  const double rear = std::max(0.0, shape.ego_rear_offset_m);
  const double half_width =
      std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m);
  geom::Point2D local_begin;
  geom::Point2D local_end;
  if (face == EgoContactFace::kFront || face == EgoContactFace::kRear) {
    const double x = face == EgoContactFace::kFront ? front : -rear;
    local_begin = {x, -half_width};
    local_end = {x, half_width};
  } else {
    const double y = face == EgoContactFace::kLeft ? half_width : -half_width;
    local_begin = {-rear, y};
    local_end = {front, y};
  }
  const auto begin = LocalToWorld(contact.ego_reference, contact.ego_heading,
                                local_begin);
  const auto end = LocalToWorld(contact.ego_reference, contact.ego_heading,
                              local_end);
  LocalPolygonBounds bounds;
  const auto include = [&](const geom::Point2D& point) {
    const auto local = WorldToLocal(contact.ego_reference, contact.ego_heading,
                                    point);
    bounds.valid = true;
    bounds.min_x = std::min(bounds.min_x, local.x);
    bounds.max_x = std::max(bounds.max_x, local.x);
    bounds.min_y = std::min(bounds.min_y, local.y);
    bounds.max_y = std::max(bounds.max_y, local.y);
  };
  if (geom::IsPointInsidePolygon(begin, object_polygon)) {
    include(begin);
  }
  if (geom::IsPointInsidePolygon(end, object_polygon)) {
    include(end);
  }
  for (std::size_t i = 0; i < object_polygon.size(); ++i) {
    const auto& a = object_polygon[i];
    const auto& b = object_polygon[(i + 1U) % object_polygon.size()];
    geom::Point2D intersection;
    if (SegmentIntersectionPoint(begin, end, a, b, &intersection)) {
      include(intersection);
    }
    // A collinear edge can cover more than the one returned intersection.
    if (geom::IsPointOnSegment(a, begin, end)) {
      include(a);
    }
    if (geom::IsPointOnSegment(b, begin, end)) {
      include(b);
    }
  }
  return bounds;
}

std::vector<std::size_t> TouchingObstacleEdgeIndices(
    const geom::Polygon2D& object_polygon, const geom::Point2D& side_begin,
    const geom::Point2D& side_end) {
  std::vector<std::size_t> edges;
  if (object_polygon.size() < 2U) {
    return edges;
  }
  const std::size_t edge_count =
      object_polygon.size() == 2U ? 1U : object_polygon.size();
  for (std::size_t i = 0; i < edge_count; ++i) {
    const geom::Point2D& a = object_polygon[i];
    const geom::Point2D& b = object_polygon[(i + 1U) % object_polygon.size()];
    if (geom::DistanceSegmentToSegment(a, b, side_begin, side_end) <=
        geom::kEpsilon) {
      edges.push_back(i);
    }
  }
  return edges;
}

void IncludeLocalX(const geom::Point2D& world_point,
                   const geom::Point2D& reference, double heading, double* min_x,
                   double* max_x) {
  if (min_x == nullptr || max_x == nullptr || !geom::IsFinitePoint(world_point)) {
    return;
  }
  const geom::Point2D local = WorldToLocal(reference, heading, world_point);
  *min_x = std::min(*min_x, local.x);
  *max_x = std::max(*max_x, local.x);
}

bool ProjectObstacleOntoSideX(const geom::Polygon2D& clear_object_polygon,
                              const geom::Polygon2D& hit_object_polygon,
                              const std::vector<std::size_t>& hit_edges,
                              const CollisionContactDetail& clear_contact,
                              double* min_x, double* max_x) {
  if (min_x == nullptr || max_x == nullptr || clear_object_polygon.empty()) {
    return false;
  }
  *min_x = std::numeric_limits<double>::infinity();
  *max_x = -std::numeric_limits<double>::infinity();
  const bool same_topology =
      !hit_edges.empty() &&
      clear_object_polygon.size() == hit_object_polygon.size();
  if (same_topology) {
    for (const std::size_t edge : hit_edges) {
      const std::size_t a = edge % clear_object_polygon.size();
      const std::size_t b = (edge + 1U) % clear_object_polygon.size();
      IncludeLocalX(clear_object_polygon[a], clear_contact.ego_reference,
                    clear_contact.ego_heading, min_x, max_x);
      IncludeLocalX(clear_object_polygon[b], clear_contact.ego_reference,
                    clear_contact.ego_heading, min_x, max_x);
    }
  } else {
    for (const auto& point : clear_object_polygon) {
      IncludeLocalX(point, clear_contact.ego_reference, clear_contact.ego_heading,
                    min_x, max_x);
    }
  }
  return std::isfinite(*min_x) && std::isfinite(*max_x);
}

CollisionContactRegion LongitudinalRegionFromHits(const EgoFaceHits& hits) {
  if (hits.front && !hits.rear) {
    return CollisionContactRegion::FRONT;
  }
  if (hits.rear && !hits.front) {
    return CollisionContactRegion::REAR;
  }
  return CollisionContactRegion::UNKNOWN;
}

EgoContactFace FaceFromRegion(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::FRONT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::FRONT_RIGHT:
      return EgoContactFace::kFront;
    case CollisionContactRegion::REAR:
    case CollisionContactRegion::REAR_LEFT:
    case CollisionContactRegion::REAR_RIGHT:
      return EgoContactFace::kRear;
    case CollisionContactRegion::LEFT:
      return EgoContactFace::kLeft;
    case CollisionContactRegion::RIGHT:
      return EgoContactFace::kRight;
    case CollisionContactRegion::UNKNOWN:
    default:
      return EgoContactFace::kFront;
  }
}

CollisionContactRegion ClassifySideProjection(
    bool hit_left, const EgoFaceHits& hit_faces, double proj_min_x,
    double proj_max_x, const LocalPolygonBounds& side_contact_bounds,
    const CollisionQueryVehicleShape& shape) {
  const double front = std::max(0.0, shape.ego_front_offset_m);
  const double rear = std::max(0.0, shape.ego_rear_offset_m);
  constexpr double kOnSegmentTolM = 1.0e-3;
  constexpr double kCornerTolM = 0.15;
  if (proj_min_x > front + kOnSegmentTolM) {
    return CollisionContactRegion::FRONT;
  }
  if (proj_max_x < -rear - kOnSegmentTolM) {
    return CollisionContactRegion::REAR;
  }
  // The last-clear edge projection distinguishes entry ahead/behind the body.
  // Corner proximity must use the actual overlap with the side face, rather
  // than the full endpoints of a long diagonal obstacle edge.
  const double overlap_min = side_contact_bounds.valid
                                 ? side_contact_bounds.min_x
                                 : std::max(proj_min_x, -rear);
  const double overlap_max = side_contact_bounds.valid
                                 ? side_contact_bounds.max_x
                                 : std::min(proj_max_x, front);
  const bool near_front = overlap_min >= front - kCornerTolM;
  const bool near_rear = overlap_max <= -rear + kCornerTolM;
  if (hit_faces.front && near_front && !near_rear) {
    return hit_left ? CollisionContactRegion::FRONT_LEFT
                    : CollisionContactRegion::FRONT_RIGHT;
  }
  if (hit_faces.rear && near_rear && !near_front) {
    return hit_left ? CollisionContactRegion::REAR_LEFT
                    : CollisionContactRegion::REAR_RIGHT;
  }
  return hit_left ? CollisionContactRegion::LEFT : CollisionContactRegion::RIGHT;
}

CollisionContactRegion ClassifyContactRegion(
    const geom::Polygon2D& object_polygon,
    const geom::Point2D& contact_point,
    const geom::Point2D& ego_reference,
    double ego_heading,
    const CollisionQueryVehicleShape& shape,
    uint8_t* overlap_face_mask) {
  const CollisionContactRegion fallback = ClassifyContactRegionByNearestFace(
      contact_point, ego_reference, ego_heading, shape);
  const auto ego_box = geom::BuildVehicleBoxFromReference(
      ego_reference, ego_heading, shape.ego_front_offset_m,
      shape.ego_rear_offset_m,
      shape.ego_half_width_m + shape.lateral_buffer_m);
  if (ego_box.size() != 4 || object_polygon.empty()) {
    return fallback;
  }
  // Vertex order: 0=FL, 1=FR, 2=RR, 3=RL.
  const bool hit_front =
      PolygonTouchesSegment(object_polygon, ego_box[0], ego_box[1]);
  const bool hit_right =
      PolygonTouchesSegment(object_polygon, ego_box[1], ego_box[2]);
  const bool hit_rear =
      PolygonTouchesSegment(object_polygon, ego_box[2], ego_box[3]);
  const bool hit_left =
      PolygonTouchesSegment(object_polygon, ego_box[3], ego_box[0]);
  if (overlap_face_mask != nullptr) {
    *overlap_face_mask = 0;
    if (hit_front) {
      *overlap_face_mask |= kEgoOverlapFaceFront;
    }
    if (hit_rear) {
      *overlap_face_mask |= kEgoOverlapFaceRear;
    }
    if (hit_left) {
      *overlap_face_mask |= kEgoOverlapFaceLeft;
    }
    if (hit_right) {
      *overlap_face_mask |= kEgoOverlapFaceRight;
    }
  }
  if (!hit_front && !hit_rear && !hit_left && !hit_right) {
    return fallback;
  }
  return CombineContactFaces(hit_front, hit_rear, hit_left, hit_right,
                             fallback);
}

CollisionContactDetail RefineFirstOverlap(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end,
    const CollisionQueryVehicleShape& shape,
    const CollisionQueryPathOptions& options,
    const CollisionQueryObject& object) {
  CollisionContactDetail result;
  geom::Point2D direction;
  if (!BuildSegmentDirection(start, end, &direction)) {
    return result;
  }
  const double fallback_heading = std::atan2(direction.y, direction.x);
  const double start_heading =
      geom::IsFinite(start.theta) ? start.theta : fallback_heading;
  const double end_heading =
      geom::IsFinite(end.theta) ? end.theta : fallback_heading;

  const auto describe_at_ratio =
      [&](double ratio, bool* overlap) {
        WorldModelTrajectoryPoint point;
        point.x = start.x + (end.x - start.x) * ratio;
        point.y = start.y + (end.y - start.y) * ratio;
        point.s = start.s + (end.s - start.s) * ratio;
        point.relative_time =
            start.relative_time +
            (end.relative_time - start.relative_time) * ratio;
        point.theta =
            InterpolateHeading(start_heading, end_heading, ratio);
        if (start.articulation_angle_valid &&
            end.articulation_angle_valid) {
          point.articulation_angle_rad = InterpolateHeading(
              start.articulation_angle_rad,
              end.articulation_angle_rad, ratio);
          point.articulation_angle_valid = true;
        }
        const auto shifted = ShiftPoint(point, direction, options);
        const geom::Point2D ego_reference = ToPoint(shifted);
        const auto ego_polygon = geom::BuildVehicleBoxFromReference(
            ego_reference, point.theta,
            std::max(0.0, shape.ego_front_offset_m),
            std::max(0.0, shape.ego_rear_offset_m),
            std::max(0.0,
                     shape.ego_half_width_m + shape.lateral_buffer_m));
        const auto object_polygon =
            ProjectCollisionObjectPolygon(object, point.relative_time);
        *overlap =
            geom::DistancePolygonToPolygon(ego_polygon, object_polygon) <=
            geom::kEpsilon;
        auto detail = DescribeCollisionContact(
            ego_polygon, object_polygon, ego_reference, point.theta, shape,
            point.relative_time, point.s);
        detail.articulation_angle_valid =
            point.articulation_angle_valid;
        detail.articulation_angle_rad = point.articulation_angle_rad;
        return detail;
      };

  bool start_overlap = false;
  auto start_detail = describe_at_ratio(0.0, &start_overlap);
  if (start_overlap) {
    return start_detail;
  }

  const double translation_m =
      std::hypot(end.x - start.x, end.y - start.y);
  const double duration_sec =
      std::fabs(end.relative_time - start.relative_time);
  double object_motion_m = 0.0;
  if (object.selected_trajectory != nullptr) {
    const auto begin_polygon = ProjectCollisionObjectPolygon(object, start.relative_time);
    const auto end_polygon = ProjectCollisionObjectPolygon(object, end.relative_time);
    for (std::size_t i = 0; i < std::min(begin_polygon.size(), end_polygon.size()); ++i) {
      object_motion_m = std::max(object_motion_m, std::hypot(
          end_polygon[i].x - begin_polygon[i].x,
          end_polygon[i].y - begin_polygon[i].y));
    }
  } else if (object.has_velocity || object.has_acceleration) {
    const double ax = object.has_acceleration ? object.ax : 0.0;
    const double ay = object.has_acceleration ? object.ay : 0.0;
    const double dx =
        object.vx * duration_sec + 0.5 * ax * duration_sec * duration_sec;
    const double dy =
        object.vy * duration_sec + 0.5 * ay * duration_sec * duration_sec;
    object_motion_m = std::hypot(dx, dy);
  }
  const double radius_m =
      std::hypot(std::max(shape.ego_front_offset_m,
                          shape.ego_rear_offset_m),
                 shape.ego_half_width_m + shape.lateral_buffer_m);
  const double rotation_motion_m =
      radius_m *
      std::fabs(geom::NormalizeAngle(end_heading - start_heading));
  const int sample_count = std::max(
      16, std::min(512, static_cast<int>(std::ceil(
                            (translation_m + object_motion_m +
                             rotation_motion_m) /
                            0.05))));
  double lower_ratio = 0.0;
  double upper_ratio = 0.0;
  CollisionContactDetail lower_detail = start_detail;
  CollisionContactDetail previous_detail = start_detail;
  CollisionContactDetail upper_detail;
  bool bracketed = false;
  for (int i = 1; i <= sample_count; ++i) {
    const double ratio =
        static_cast<double>(i) / static_cast<double>(sample_count);
    bool overlap = false;
    auto detail = describe_at_ratio(ratio, &overlap);
    if (overlap) {
      lower_ratio =
          static_cast<double>(i - 1) / static_cast<double>(sample_count);
      upper_ratio = ratio;
      lower_detail = previous_detail;
      upper_detail = detail;
      bracketed = true;
      break;
    }
    previous_detail = detail;
  }
  if (!bracketed) {
    return result;
  }
  const int refine_iterations = std::max(0, options.max_refine_iterations);
  for (int iteration = 0; iteration < refine_iterations; ++iteration) {
    const double middle_ratio = 0.5 * (lower_ratio + upper_ratio);
    bool overlap = false;
    auto detail = describe_at_ratio(middle_ratio, &overlap);
    if (overlap) {
      upper_ratio = middle_ratio;
      upper_detail = detail;
    } else {
      lower_ratio = middle_ratio;
      lower_detail = detail;
    }
  }

  CollisionContactDetail annotated_detail = upper_detail;
  RefineContactRegion(
      lower_detail, upper_detail,
      ProjectCollisionObjectPolygon(object, lower_detail.time_sec),
      ProjectCollisionObjectPolygon(object, upper_detail.time_sec), shape,
      &annotated_detail, options.contact_region_refine_iterations);
  return annotated_detail;
}

void UpdateShapeResult(const CollisionQueryObject& object,
                       const geom::Polygon2D& object_polygon,
                       const geom::Polygon2D& ego_polygon,
                       const WorldModelTrajectoryPoint& start,
                       const WorldModelTrajectoryPoint& end,
                       double distance_m,
                       const CollisionContactDetail& contact_detail,
                       CollisionQueryShapeResult* shape_result) {
  if (shape_result == nullptr) {
    return;
  }
  shape_result->evaluated = true;
  ++shape_result->precise_distance_count;
  if (distance_m <= geom::kEpsilon) {
    shape_result->has_overlap = true;
  }
  if (!IsBetterContact(distance_m, *shape_result)) {
    return;
  }
  shape_result->min_clearance_m = distance_m;
  CollisionQueryContact contact;
  contact.valid = true;
  contact.overlap = distance_m <= geom::kEpsilon;
  contact.object_id = object.id;
  contact.object_index = object.index;
  contact.clearance_m = distance_m;
  contact.path_s_begin = start.s;
  contact.path_s_end = end.s;
  contact.time_begin = start.relative_time;
  contact.time_end = end.relative_time;
  contact.ego_begin = ToPoint(start);
  contact.ego_end = ToPoint(end);
  contact.object_center = CollisionPolygonCenter(object_polygon);
  contact.object_dynamic = IsDynamicObject(object);
  contact.object_has_velocity = object.has_velocity;
  contact.object_vx = object.vx;
  contact.object_vy = object.vy;
  contact.ego_polygon = ego_polygon;
  contact.object_polygon = object_polygon;
  contact.contact_detail = contact_detail;
  shape_result->closest = std::move(contact);
}

void UpdatePolygonSampleResult(const CollisionQueryObject& object,
                               const geom::Polygon2D& object_polygon,
                               const CollisionQueryPolygonSample& sample,
                               double distance_m,
                               CollisionQueryShapeResult* shape_result) {
  if (shape_result == nullptr) {
    return;
  }
  shape_result->evaluated = true;
  ++shape_result->precise_distance_count;
  if (distance_m <= geom::kEpsilon) {
    shape_result->has_overlap = true;
    CollisionQueryContact first_contact;
    first_contact.valid = true;
    first_contact.overlap = true;
    first_contact.object_id = object.id;
    first_contact.object_index = object.index;
    first_contact.clearance_m = distance_m;
    first_contact.path_s_begin = sample.path_s_begin;
    first_contact.path_s_end = sample.path_s_end;
    first_contact.time_begin = sample.time_begin;
    first_contact.time_end = sample.time_end;
    first_contact.object_center = CollisionPolygonCenter(object_polygon);
    first_contact.object_dynamic = IsDynamicObject(object);
    first_contact.object_has_velocity = object.has_velocity;
    first_contact.object_vx = object.vx;
    first_contact.object_vy = object.vy;
    first_contact.ego_polygon = sample.polygon;
    first_contact.object_polygon = object_polygon;
    if (!shape_result->first_overlap.valid ||
        sample.time_begin < shape_result->first_overlap.time_begin) {
      shape_result->first_overlap = std::move(first_contact);
    }
  }
  if (!IsBetterContact(distance_m, *shape_result)) {
    return;
  }
  shape_result->min_clearance_m = distance_m;
  CollisionQueryContact contact;
  contact.valid = true;
  contact.overlap = distance_m <= geom::kEpsilon;
  contact.object_id = object.id;
  contact.object_index = object.index;
  contact.clearance_m = distance_m;
  contact.path_s_begin = sample.path_s_begin;
  contact.path_s_end = sample.path_s_end;
  contact.time_begin = sample.time_begin;
  contact.time_end = sample.time_end;
  contact.object_center = CollisionPolygonCenter(object_polygon);
  contact.object_dynamic = IsDynamicObject(object);
  contact.object_has_velocity = object.has_velocity;
  contact.object_vx = object.vx;
  contact.object_vy = object.vy;
  contact.ego_polygon = sample.polygon;
  contact.object_polygon = object_polygon;
  shape_result->closest = std::move(contact);
}

}  // namespace

const CollisionQueryShapeResult* CollisionQueryResult::FindShape(
    const std::string& label) const {
  for (const auto& shape : shapes) {
    if (shape.label == label) {
      return &shape;
    }
  }
  return nullptr;
}

bool IsUsableCollisionTrajectoryPoint(
    const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

double DefaultCollisionQueryShiftRampS(double lateral_shift_m) {
  constexpr double kMinRampS = 8.0;
  constexpr double kMaxRampS = 18.0;
  return geom::Clamp(std::max(0.0, lateral_shift_m) * 4.0,
                     kMinRampS, kMaxRampS);
}

std::vector<WorldModelTrajectoryPoint> BuildTrailerCollisionTrajectory(
    const std::vector<WorldModelTrajectoryPoint>& tractor_trajectory,
    const CollisionQueryTrailerGeometry& geometry) {
  std::vector<WorldModelTrajectoryPoint> trailer_trajectory;
  if (!geometry.enabled || tractor_trajectory.empty() ||
      geometry.hitch_to_trailer_axle_m <= geom::kEpsilon) {
    return trailer_trajectory;
  }
  trailer_trajectory.reserve(tractor_trajectory.size());
  for (const auto& tractor : tractor_trajectory) {
    if (!IsUsableCollisionTrajectoryPoint(tractor) ||
        !tractor.theta_sub_valid ||
        !geom::IsFinite(tractor.theta_sub) ||
        !geom::IsFinite(tractor.theta)) {
      return std::vector<WorldModelTrajectoryPoint>{};
    }
    const double hitch_x =
        tractor.x - geometry.tractor_rear_axle_to_hitch_m *
                        std::cos(tractor.theta);
    const double hitch_y =
        tractor.y - geometry.tractor_rear_axle_to_hitch_m *
                        std::sin(tractor.theta);
    WorldModelTrajectoryPoint trailer = tractor;
    trailer.x = hitch_x - geometry.hitch_to_trailer_axle_m *
                              std::cos(tractor.theta_sub);
    trailer.y = hitch_y - geometry.hitch_to_trailer_axle_m *
                              std::sin(tractor.theta_sub);
    trailer.theta = tractor.theta_sub;
    trailer.articulation_angle_rad = geom::NormalizeAngle(
        tractor.theta - tractor.theta_sub);
    trailer.articulation_angle_valid = true;
    trailer_trajectory.emplace_back(std::move(trailer));
  }
  return trailer_trajectory;
}

geom::Polygon2D BuildCollisionSweptVehiclePolygon(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end,
    const CollisionQueryVehicleShape& shape,
    const CollisionQueryPathOptions& options) {
  geom::Point2D direction;
  if (!BuildSegmentDirection(start, end, &direction)) {
    return geom::Polygon2D{};
  }
  const auto shifted_start = ShiftPoint(start, direction, options);
  const auto shifted_end = ShiftPoint(end, direction, options);
  const double fallback_heading = std::atan2(direction.y, direction.x);
  const double start_heading =
      geom::IsFinite(start.theta) ? start.theta : fallback_heading;
  const double end_heading =
      geom::IsFinite(end.theta) ? end.theta : fallback_heading;

  geom::Pose2D start_pose;
  start_pose.position = ToPoint(shifted_start);
  start_pose.heading = start_heading;
  geom::Pose2D end_pose;
  end_pose.position = ToPoint(shifted_end);
  end_pose.heading = end_heading;
  return geom::BuildCornerSampledSweptBox(
      start_pose, end_pose,
      std::max(0.0, shape.ego_front_offset_m),
      std::max(0.0, shape.ego_rear_offset_m),
      std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m));
}

geom::Polygon2D ProjectCollisionObjectPolygon(
    const CollisionQueryObject& object,
    double time_sec) {
  if (object.selected_trajectory != nullptr) {
    WorldModelObstacle::TrajectoryPoint pose;
    if (!SampleSelectedPredictionTrajectory(*object.selected_trajectory,
                                            time_sec, &pose)) return {};
    return geom::BuildOrientedBox({pose.x, pose.y}, pose.theta,
        object.prediction_half_length_m, object.prediction_half_width_m);
  }
  if (!IsDynamicObject(object) || !geom::IsFinite(time_sec) ||
      time_sec <= 0.0) {
    return object.polygon;
  }
  const double ax = object.has_acceleration ? object.ax : 0.0;
  const double ay = object.has_acceleration ? object.ay : 0.0;
  const double dx = object.vx * time_sec + 0.5 * ax * time_sec * time_sec;
  const double dy = object.vy * time_sec + 0.5 * ay * time_sec * time_sec;
  geom::Polygon2D translated;
  translated.reserve(object.polygon.size());
  for (const auto& point : object.polygon) {
    translated.push_back(geom::Point2D{point.x + dx, point.y + dy});
  }
  return translated;
}

geom::Point2D CollisionPolygonCenter(const geom::Polygon2D& polygon) {
  geom::Point2D center;
  if (polygon.empty()) {
    return center;
  }
  for (const auto& point : polygon) {
    center.x += point.x;
    center.y += point.y;
  }
  center.x /= static_cast<double>(polygon.size());
  center.y /= static_cast<double>(polygon.size());
  return center;
}

const char* CollisionContactRegionToString(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::FRONT:
      return "FRONT";
    case CollisionContactRegion::REAR:
      return "REAR";
    case CollisionContactRegion::LEFT:
      return "LEFT";
    case CollisionContactRegion::RIGHT:
      return "RIGHT";
    case CollisionContactRegion::FRONT_LEFT:
      return "FRONT_LEFT";
    case CollisionContactRegion::FRONT_RIGHT:
      return "FRONT_RIGHT";
    case CollisionContactRegion::REAR_LEFT:
      return "REAR_LEFT";
    case CollisionContactRegion::REAR_RIGHT:
      return "REAR_RIGHT";
    case CollisionContactRegion::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

const char* EgoCollisionTrajectorySourceToString(
    EgoCollisionTrajectorySource source) {
  switch (source) {
    case EgoCollisionTrajectorySource::PREDICTED:
      return "PREDICTED";
    case EgoCollisionTrajectorySource::YAW_RATE:
      return "YAW_RATE";
    case EgoCollisionTrajectorySource::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

CollisionContactDetail DescribeCollisionContact(
    const geom::Polygon2D& ego_polygon,
    const geom::Polygon2D& object_polygon,
    const geom::Point2D& ego_reference,
    double ego_heading,
    const CollisionQueryVehicleShape& shape,
    double time_sec,
    double path_s) {
  CollisionContactDetail detail;
  if (ego_polygon.empty() || object_polygon.empty() ||
      !geom::IsFinitePoint(ego_reference) ||
      !geom::IsFinite(ego_heading)) {
    return detail;
  }
  detail.valid = true;
  detail.time_sec = time_sec;
  detail.path_s = path_s;
  detail.ego_reference = ego_reference;
  detail.ego_heading = ego_heading;
  detail.object_center = CollisionPolygonCenter(object_polygon);
  detail.point = RepresentativeContactPoint(ego_polygon, object_polygon);
  detail.region = ClassifyContactRegion(
      object_polygon, detail.point, ego_reference, ego_heading, shape,
      &detail.overlap_face_mask);
  detail.body = shape.body;
  return detail;
}


bool RefineContactRegion(
    const CollisionContactDetail& clear_contact,
    const CollisionContactDetail& hit_contact,
    const geometry::Polygon2D& clear_object_polygon,
    const geometry::Polygon2D& hit_object_polygon,
    const CollisionQueryVehicleShape& shape,
    CollisionContactDetail* annotated_hit_contact,
    int refine_iterations) {
  if (annotated_hit_contact == nullptr) {
    return false;
  }
  *annotated_hit_contact = hit_contact;
  if (!clear_contact.valid || !hit_contact.valid ||
      clear_object_polygon.empty() || hit_object_polygon.empty() ||
      !geom::IsFinitePoint(clear_contact.ego_reference) ||
      !geom::IsFinitePoint(hit_contact.ego_reference) ||
      !geom::IsFinite(clear_contact.ego_heading) ||
      !geom::IsFinite(hit_contact.ego_heading)) {
    return false;
  }

  double lower_ratio = 0.0;
  double upper_ratio = 1.0;
  CollisionContactDetail lower_contact = clear_contact;
  CollisionContactDetail upper_contact = hit_contact;
  geom::Polygon2D lower_object = clear_object_polygon;
  geom::Polygon2D upper_object = hit_object_polygon;
  const int bisections = std::max(0, refine_iterations);
  const bool can_interpolate =
      clear_object_polygon.size() == hit_object_polygon.size();
  for (int iteration = 0; iteration < bisections && can_interpolate;
       ++iteration) {
    const double middle_ratio = 0.5 * (lower_ratio + upper_ratio);
    const geom::Point2D reference = InterpolatePoint(
        clear_contact.ego_reference, hit_contact.ego_reference, middle_ratio);
    const double heading = InterpolateHeading(
        clear_contact.ego_heading, hit_contact.ego_heading, middle_ratio);
    const geom::Polygon2D middle_object = InterpolatePolygon(
        clear_object_polygon, hit_object_polygon, middle_ratio);
    const geom::Polygon2D ego_polygon = BuildEgoBox(reference, heading, shape);
    const bool overlap =
        geom::DistancePolygonToPolygon(ego_polygon, middle_object) <=
        geom::kEpsilon;
    CollisionContactDetail middle_contact = DescribeCollisionContact(
        ego_polygon, middle_object, reference, heading, shape,
        clear_contact.time_sec +
            (hit_contact.time_sec - clear_contact.time_sec) * middle_ratio,
        clear_contact.path_s +
            (hit_contact.path_s - clear_contact.path_s) * middle_ratio);
    if (clear_contact.articulation_angle_valid &&
        hit_contact.articulation_angle_valid) {
      middle_contact.articulation_angle_valid = true;
      middle_contact.articulation_angle_rad = InterpolateHeading(
          clear_contact.articulation_angle_rad,
          hit_contact.articulation_angle_rad, middle_ratio);
    }
    if (overlap) {
      upper_ratio = middle_ratio;
      upper_contact = middle_contact;
      upper_object = middle_object;
    } else {
      lower_ratio = middle_ratio;
      lower_contact = middle_contact;
      lower_object = middle_object;
    }
  }

  const geom::Polygon2D hit_ego =
      BuildEgoBox(upper_contact.ego_reference, upper_contact.ego_heading, shape);
  const EgoFaceHits hits = ComputeEgoFaceHits(upper_object, hit_ego);
  CollisionContactRegion first_region = LongitudinalRegionFromHits(hits);
  if (hits.left && hits.right) {
    if (first_region == CollisionContactRegion::UNKNOWN) {
      first_region = ClassifyContactRegionByNearestFace(
          upper_contact.point, upper_contact.ego_reference,
          upper_contact.ego_heading, shape);
    }
  } else if (hits.left || hits.right) {
    const bool hit_left = hits.left;
    const geom::Point2D side_begin =
        hit_left ? hit_ego[3] : hit_ego[1];
    const geom::Point2D side_end = hit_left ? hit_ego[0] : hit_ego[2];
    const auto touching_edges =
        TouchingObstacleEdgeIndices(upper_object, side_begin, side_end);
    double proj_min_x = 0.0;
    double proj_max_x = 0.0;
    if (ProjectObstacleOntoSideX(lower_object, upper_object, touching_edges,
                                 lower_contact, &proj_min_x, &proj_max_x)) {
      const auto side_contact_bounds = ComputeFaceContactBounds(
          upper_object, upper_contact,
          hit_left ? EgoContactFace::kLeft : EgoContactFace::kRight, shape);
      first_region = ClassifySideProjection(hit_left, hits, proj_min_x,
                                            proj_max_x, side_contact_bounds,
                                            shape);
    } else {
      first_region =
          hit_left ? CollisionContactRegion::LEFT : CollisionContactRegion::RIGHT;
    }
  } else if (first_region == CollisionContactRegion::UNKNOWN) {
    first_region = ClassifyContactRegionByNearestFace(
        upper_contact.point, upper_contact.ego_reference,
        upper_contact.ego_heading, shape);
  }

  if (first_region == CollisionContactRegion::UNKNOWN) {
    return false;
  }

  const LocalPolygonBounds contact_bounds = ComputeLocalPolygonBounds(
      upper_object, upper_contact.ego_reference, upper_contact.ego_heading);
  geom::Point2D local_point =
      ContactPointOnFace(FaceFromRegion(first_region), contact_bounds, shape);
  if (first_region == CollisionContactRegion::FRONT_LEFT ||
      first_region == CollisionContactRegion::FRONT_RIGHT ||
      first_region == CollisionContactRegion::REAR_LEFT ||
      first_region == CollisionContactRegion::REAR_RIGHT) {
    const double front = std::max(0.0, shape.ego_front_offset_m);
    const double rear = std::max(0.0, shape.ego_rear_offset_m);
    const double half_width =
        std::max(0.0, shape.ego_half_width_m + shape.lateral_buffer_m);
    local_point.x =
        (first_region == CollisionContactRegion::FRONT_LEFT ||
         first_region == CollisionContactRegion::FRONT_RIGHT)
            ? front
            : -rear;
    local_point.y =
        (first_region == CollisionContactRegion::FRONT_LEFT ||
         first_region == CollisionContactRegion::REAR_LEFT)
            ? half_width
            : -half_width;
  }

  annotated_hit_contact->region = first_region;
  annotated_hit_contact->point = LocalToWorld(
      upper_contact.ego_reference, upper_contact.ego_heading, local_point);
  annotated_hit_contact->time_sec = upper_contact.time_sec;
  annotated_hit_contact->path_s = upper_contact.path_s;
  annotated_hit_contact->ego_reference = upper_contact.ego_reference;
  annotated_hit_contact->ego_heading = upper_contact.ego_heading;
  annotated_hit_contact->overlap_face_mask = upper_contact.overlap_face_mask;
  return true;
}

CollisionQueryResult QueryPathCollision(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<CollisionQueryObject>& objects,
    const std::vector<CollisionQueryVehicleShape>& shapes,
    const CollisionQueryPathOptions& options) {
  CollisionQueryResult result;
  result.shapes.reserve(shapes.size());
  for (const auto& shape : shapes) {
    CollisionQueryShapeResult shape_result;
    shape_result.label = shape.label;
    result.shapes.emplace_back(std::move(shape_result));
  }
  if (trajectory_points.empty() || objects.empty() || shapes.empty()) {
    return result;
  }
  const auto query_start = SteadyClock::now();
  const auto is_timed_out = [&query_start, &options]() {
    return options.max_duration_ms > 0.0 &&
           ElapsedMs(query_start) >= options.max_duration_ms;
  };

  const auto evaluate_segment =
      [&](const WorldModelTrajectoryPoint& start,
          const WorldModelTrajectoryPoint& end) -> bool {
    if (is_timed_out()) {
      result.timed_out = true;
      return false;
    }
    ++result.stats.checked_segment_count;
    result.evaluated = true;

    std::vector<geom::Polygon2D> swept_polygons;
    std::vector<Bounds2D> swept_bounds;
    swept_polygons.reserve(shapes.size());
    swept_bounds.reserve(shapes.size());
    const auto swept_start = SteadyClock::now();
    for (const auto& shape : shapes) {
      auto polygon =
          BuildCollisionSweptVehiclePolygon(start, end, shape, options);
      if (!polygon.empty()) {
        ++result.stats.swept_polygon_count;
      }
      swept_bounds.emplace_back(ComputeBounds(polygon));
      swept_polygons.emplace_back(std::move(polygon));
    }
    result.stats.swept_polygon_build_ms += ElapsedMs(swept_start);

    const double sample_time =
        0.5 * (start.relative_time + end.relative_time);
    for (const auto& object : objects) {
      if (is_timed_out()) {
        result.timed_out = true;
        return false;
      }
      ++result.stats.checked_pair_count;
      const auto projection_start = SteadyClock::now();
      const auto object_polygon = ProjectCollisionObjectPolygon(
          object, sample_time);
      result.stats.object_projection_ms += ElapsedMs(projection_start);
      const Bounds2D object_bounds = ComputeBounds(object_polygon);
      CollisionQueryPairResult pair_result;
      pair_result.object_id = object.id;
      pair_result.object_index = object.index;
      pair_result.path_s_begin = start.s;
      pair_result.path_s_end = end.s;
      pair_result.time_begin = start.relative_time;
      pair_result.time_end = end.relative_time;
      pair_result.ego_begin = ToPoint(start);
      pair_result.ego_end = ToPoint(end);
      pair_result.object_center = CollisionPolygonCenter(object_polygon);
      pair_result.object_dynamic = IsDynamicObject(object);
      pair_result.object_has_velocity = object.has_velocity;
      pair_result.object_vx = object.vx;
      pair_result.object_vy = object.vy;

      for (std::size_t shape_index = 0; shape_index < shapes.size();
           ++shape_index) {
        if (is_timed_out()) {
          result.timed_out = true;
          return false;
        }
        if (swept_polygons[shape_index].empty() ||
            !BoundsOverlap(swept_bounds[shape_index], object_bounds,
                           options.broad_phase_expansion_m)) {
          continue;
        }
        const auto precise_start = SteadyClock::now();
        const double distance_m = geom::DistancePolygonToPolygon(
            swept_polygons[shape_index], object_polygon);
        const double precise_elapsed_ms = ElapsedMs(precise_start);
        result.stats.precise_distance_ms += precise_elapsed_ms;
        result.shapes[shape_index].precise_distance_ms += precise_elapsed_ms;
        CollisionContactDetail contact_detail;
        if (distance_m <= geom::kEpsilon) {
          contact_detail = RefineFirstOverlap(
              start, end, shapes[shape_index], options, object);
        }
        CollisionQueryShapeDistance shape_distance;
        shape_distance.label = shapes[shape_index].label;
        shape_distance.clearance_m = distance_m;
        shape_distance.contact_detail = contact_detail;
        pair_result.valid = true;
        pair_result.shape_distances.emplace_back(std::move(shape_distance));
        UpdateShapeResult(object, object_polygon, swept_polygons[shape_index],
                          start, end, distance_m, contact_detail,
                          &result.shapes[shape_index]);
        if (options.stop_on_first_overlap &&
            distance_m <= geom::kEpsilon) {
          result.pairs.emplace_back(std::move(pair_result));
          return false;
        }
      }
      if (pair_result.valid) {
        result.pairs.emplace_back(std::move(pair_result));
      }
    }
    return true;
  };

  if (trajectory_points.size() == 1) {
    const auto& point = trajectory_points.front();
    if (IsUsableCollisionTrajectoryPoint(point) && point.s >= 0.0 &&
        point.s <= options.max_consider_path_s_m &&
        PointAfterQueryStart(point, options.min_consider_time_sec) &&
        PointInsideTimeWindow(point, options.max_consider_time_sec)) {
      evaluate_segment(point, point);
    }
    return result;
  }

  for (std::size_t i = 1; i < trajectory_points.size(); ++i) {
    const auto& start = trajectory_points[i - 1];
    const auto& end = trajectory_points[i];
    if (!IsUsableCollisionTrajectoryPoint(start) ||
        !IsUsableCollisionTrajectoryPoint(end) ||
        !SegmentTouchesPathWindow(start, end,
                                  options.max_consider_path_s_m) ||
        !SegmentTouchesTimeWindow(start, end,
                                  options.max_consider_time_sec)) {
      continue;
    }
    const WorldModelTrajectoryPoint clipped_end =
        ClipSegmentEndToTime(start, end, options.max_consider_time_sec);
    if (!PointAfterQueryStart(clipped_end, options.min_consider_time_sec)) {
      continue;
    }
    const WorldModelTrajectoryPoint clipped_start =
        ClipSegmentStartToTime(start, clipped_end, options.min_consider_time_sec);
    if (!evaluate_segment(clipped_start, clipped_end)) {
      return result;
    }
  }
  return result;
}

CollisionQueryResult QueryPolygonSamplesCollision(
    const std::vector<CollisionQueryPolygonSample>& samples,
    const std::vector<CollisionQueryObject>& objects,
    const std::string& shape_label,
    double broad_phase_expansion_m,
    bool stop_on_first_overlap) {
  CollisionQueryResult result;
  CollisionQueryShapeResult shape_result;
  shape_result.label = shape_label;
  result.shapes.emplace_back(std::move(shape_result));
  if (samples.empty() || objects.empty()) {
    return result;
  }

  for (const auto& sample : samples) {
    ++result.stats.checked_segment_count;
    result.evaluated = true;
    const Bounds2D sample_bounds = ComputeBounds(sample.polygon);
    const double sample_time = 0.5 * (sample.time_begin + sample.time_end);
    for (const auto& object : objects) {
      ++result.stats.checked_pair_count;
      const auto projection_start = SteadyClock::now();
      const auto object_polygon =
          ProjectCollisionObjectPolygon(object, sample_time);
      result.stats.object_projection_ms += ElapsedMs(projection_start);
      const Bounds2D object_bounds = ComputeBounds(object_polygon);
      if (!BoundsOverlap(sample_bounds, object_bounds,
                         broad_phase_expansion_m)) {
        continue;
      }
      const auto precise_start = SteadyClock::now();
      const double distance_m =
          geom::DistancePolygonToPolygon(sample.polygon, object_polygon);
      const double precise_elapsed_ms = ElapsedMs(precise_start);
      result.stats.precise_distance_ms += precise_elapsed_ms;
      result.shapes.front().precise_distance_ms += precise_elapsed_ms;
      UpdatePolygonSampleResult(object, object_polygon, sample, distance_m,
                                &result.shapes.front());
      if (stop_on_first_overlap && distance_m <= geom::kEpsilon) {
        return result;
      }
    }
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
