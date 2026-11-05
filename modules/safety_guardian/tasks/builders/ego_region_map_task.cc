/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/ego_region_map_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/ego/trailer_signal_resolver.h"
#include "common/geometry/geometry2d.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr double kEpsilon = 1.0e-6;
constexpr double kKphToMps = 1.0 / 3.6;
// pnc::GearPosition::GEAR_R / pnc::Direction::BACKWARD
constexpr uint32_t kGearReverse = 2;
constexpr uint32_t kDirectionBackward = 1;

struct VehicleBodyPose {
  geom::Point2D reference;
  double heading = 0.0;
  double front_offset_m = 0.0;
  double rear_offset_m = 0.0;
  double half_width_m = 0.0;
};

geom::Point2D OffsetPoint(const geom::Point2D& origin, double heading,
                          double longitudinal, double lateral) {
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  return {origin.x + longitudinal * cos_h - lateral * sin_h,
          origin.y + longitudinal * sin_h + lateral * cos_h};
}

geom::Polygon2D BuildLateralStrip(const VehicleBodyPose& body,
                                  double front_extend_m, double rear_extend_m,
                                  double inner_lateral_m,
                                  double outer_lateral_m) {
  const double front = std::max(0.0, body.front_offset_m) + front_extend_m;
  const double rear = std::max(0.0, body.rear_offset_m) + rear_extend_m;
  geom::Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, front, outer_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, front, inner_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, -rear, inner_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, -rear, outer_lateral_m));
  return polygon;
}

geom::Polygon2D MergePolygons(std::vector<geom::Point2D> points) {
  return geom::ConvexHull(std::move(points));
}

geom::Polygon2D MergeTwoPolygons(const geom::Polygon2D& lhs,
                                 const geom::Polygon2D& rhs) {
  std::vector<geom::Point2D> points;
  points.reserve(lhs.size() + rhs.size());
  points.insert(points.end(), lhs.begin(), lhs.end());
  points.insert(points.end(), rhs.begin(), rhs.end());
  return MergePolygons(std::move(points));
}

template <typename PointT>
double PathSampleHeading(const std::vector<PointT>& points, std::size_t i) {
  double heading = points[i].theta;
  if (i + 1U < points.size()) {
    geom::Point2D direction;
    const geom::Point2D start{points[i].x, points[i].y};
    const geom::Point2D end{points[i + 1U].x, points[i + 1U].y};
    if (geom::BuildDirectionBetweenPoints(start, end, &direction)) {
      heading = std::atan2(direction.y, direction.x);
    }
  } else if (i > 0U) {
    geom::Point2D direction;
    const geom::Point2D start{points[i - 1U].x, points[i - 1U].y};
    const geom::Point2D end{points[i].x, points[i].y};
    if (geom::BuildDirectionBetweenPoints(start, end, &direction)) {
      heading = std::atan2(direction.y, direction.x);
    }
  }
  return heading;
}

template <typename PointT>
PointT InterpolatePathPointAtS(const PointT& a, const PointT& b, double s) {
  PointT out = a;
  const double ds = b.s - a.s;
  const double t = std::fabs(ds) > kEpsilon ? (s - a.s) / ds : 0.0;
  out.x = a.x + t * (b.x - a.x);
  out.y = a.y + t * (b.y - a.y);
  out.theta = a.theta + t * geom::NormalizeAngle(b.theta - a.theta);
  out.s = s;
  out.v = a.v + t * (b.v - a.v);
  return out;
}

template <typename PointT>
std::vector<PointT> SlicePathByS(const std::vector<PointT>& points, double min_s,
                                 double max_s) {
  std::vector<PointT> sliced;
  if (points.size() < 2U || max_s <= min_s + kEpsilon) {
    return sliced;
  }

  bool started = false;
  for (std::size_t i = 0; i + 1U < points.size(); ++i) {
    const PointT& a = points[i];
    const PointT& b = points[i + 1U];
    if (b.s < min_s - kEpsilon || a.s > max_s + kEpsilon) {
      continue;
    }
    if (!started) {
      sliced.push_back(a.s >= min_s - kEpsilon
                           ? a
                           : InterpolatePathPointAtS(a, b, min_s));
      started = true;
    }
    if (b.s <= max_s + kEpsilon) {
      sliced.push_back(b);
      continue;
    }
    sliced.push_back(InterpolatePathPointAtS(a, b, max_s));
    break;
  }
  return sliced;
}

// Continue a path sample to target_s along its attitude. A braking stop ends
// the predicted path early; the front blind strip still needs its full length.
template <typename PointT>
void ExtendPathPointToS(PointT* point, double target_s) {
  if (point == nullptr || !std::isfinite(point->s) ||
      !std::isfinite(target_s)) {
    return;
  }
  const double ds = target_s - point->s;
  if (ds <= kEpsilon || !std::isfinite(point->x) || !std::isfinite(point->y) ||
      !std::isfinite(point->theta)) {
    return;
  }
  const double kappa = std::isfinite(point->kappa) ? point->kappa : 0.0;
  if (std::fabs(kappa) <= kEpsilon) {
    point->x += ds * std::cos(point->theta);
    point->y += ds * std::sin(point->theta);
  } else {
    const double end_theta = point->theta + kappa * ds;
    point->x += (std::sin(end_theta) - std::sin(point->theta)) / kappa;
    point->y += (std::cos(point->theta) - std::cos(end_theta)) / kappa;
    point->theta = geom::NormalizeAngle(end_theta);
  }
  point->s = target_s;
}

template <typename PointT>
geom::Polygon2D BuildPathCorridor(const std::vector<PointT>& points,
                                  double half_width_m, double max_s_m,
                                  double stop_speed_mps, bool stop_on_low_speed,
                                  bool terminal_uses_point_heading = false) {
  if (points.size() < 2U || half_width_m <= kEpsilon) {
    return {};
  }

  std::vector<geom::Point2D> left;
  std::vector<geom::Point2D> right;
  left.reserve(points.size());
  right.reserve(points.size());

  const double max_s = std::max(0.0, max_s_m);
  const double half_width = std::max(0.0, half_width_m);
  bool saw_motion = false;

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta)) {
      continue;
    }
    if (point.s > max_s + kEpsilon) {
      if (i > 0U) {
        const auto clipped =
            InterpolatePathPointAtS(points[i - 1U], point, max_s);
        if (std::isfinite(clipped.x) && std::isfinite(clipped.y) &&
            std::isfinite(clipped.theta)) {
          const geom::Point2D origin{clipped.x, clipped.y};
          left.push_back(OffsetPoint(origin, clipped.theta, 0.0, half_width));
          right.push_back(
              OffsetPoint(origin, clipped.theta, 0.0, -half_width));
        }
      }
      break;
    }
    if (stop_on_low_speed) {
      if (point.v > stop_speed_mps) {
        saw_motion = true;
      } else if (saw_motion || i > 0U) {
        // Planning has already decelerated to a stop: do not extend further.
        break;
      }
    }

    const geom::Point2D origin{point.x, point.y};
    // The rear corridor's last sample is the bumper, whose theta is the body
    // heading. A chord from the previous history point yaws that cap whenever
    // the tractor track is off the trailer axis.
    const bool use_point_heading =
        terminal_uses_point_heading && (i + 1U == points.size()) &&
        std::isfinite(point.theta);
    const double heading =
        use_point_heading ? point.theta : PathSampleHeading(points, i);
    left.push_back(OffsetPoint(origin, heading, 0.0, half_width));
    right.push_back(OffsetPoint(origin, heading, 0.0, -half_width));
  }

  if (left.size() < 2U || right.size() < 2U) {
    return {};
  }

  geom::Polygon2D polygon;
  polygon.reserve(left.size() + right.size());
  polygon.insert(polygon.end(), left.begin(), left.end());
  polygon.insert(polygon.end(), right.rbegin(), right.rend());
  return polygon;
}

// Absolute path-s where a timed trajectory first drops to/below stop speed
// after having moved. False when samples never stop — path end alone is not
// a stop (timed horizons are axle-origin and may end before bumper+travel).
template <typename PointT>
bool FindLowSpeedStopS(const std::vector<PointT>& points, double stop_speed_mps,
                       double* stop_s) {
  if (stop_s == nullptr || points.size() < 2U) {
    return false;
  }
  bool saw_motion = false;
  double last_moving_s = 0.0;
  bool have_moving = false;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    if (!std::isfinite(point.s) || !std::isfinite(point.v)) {
      continue;
    }
    if (point.v > stop_speed_mps) {
      saw_motion = true;
      last_moving_s = point.s;
      have_moving = true;
      continue;
    }
    if (saw_motion || i > 0U) {
      *stop_s = have_moving ? last_moving_s : point.s;
      return true;
    }
  }
  return false;
}

// Extend a sliced path to target_s along the last sample attitude.
template <typename PointT>
void ExtendSliceToS(std::vector<PointT>* slice, double target_s) {
  if (slice == nullptr || slice->empty() || !std::isfinite(target_s)) {
    return;
  }
  if (slice->back().s + kEpsilon >= target_s) {
    return;
  }
  auto extended = slice->back();
  ExtendPathPointToS(&extended, target_s);
  if (extended.s > slice->back().s + kEpsilon) {
    slice->push_back(extended);
  }
}

// Adjacent-lane band along the path, from inner_lateral to outer_lateral,
// covering path-s in [min_s, max_s]. left_side uses +lateral (vehicle left).
template <typename PointT>
geom::Polygon2D BuildPathSideCorridor(const std::vector<PointT>& points,
                                      double inner_lateral_m,
                                      double outer_lateral_m, double min_s,
                                      double max_s, bool left_side) {
  const auto sliced = SlicePathByS(points, min_s, max_s);
  if (sliced.size() < 2U) {
    return {};
  }
  const double inner = std::max(0.0, inner_lateral_m);
  const double outer = std::max(inner, outer_lateral_m);
  const double sign = left_side ? 1.0 : -1.0;

  std::vector<geom::Point2D> outer_edge;
  std::vector<geom::Point2D> inner_edge;
  outer_edge.reserve(sliced.size());
  inner_edge.reserve(sliced.size());
  for (std::size_t i = 0; i < sliced.size(); ++i) {
    const auto& point = sliced[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta)) {
      continue;
    }
    const geom::Point2D origin{point.x, point.y};
    const double heading = PathSampleHeading(sliced, i);
    outer_edge.push_back(OffsetPoint(origin, heading, 0.0, sign * outer));
    inner_edge.push_back(OffsetPoint(origin, heading, 0.0, sign * inner));
  }
  if (outer_edge.size() < 2U || inner_edge.size() < 2U) {
    return {};
  }

  geom::Polygon2D polygon;
  polygon.reserve(outer_edge.size() + inner_edge.size());
  polygon.insert(polygon.end(), outer_edge.begin(), outer_edge.end());
  polygon.insert(polygon.end(), inner_edge.rbegin(), inner_edge.rend());
  return polygon;
}

// Spreading half-funnel along the path: centerline → outer, width grows from
// base_half_width at min_s to far_half_width at max_s.
template <typename PointT>
geom::Polygon2D BuildSpreadingPathHalfCrossing(
    const std::vector<PointT>& points, double min_s, double max_s,
    double base_half_width_m, double far_half_width_m, bool left_side) {
  const auto sliced = SlicePathByS(points, min_s, max_s);
  if (sliced.size() < 2U) {
    return {};
  }
  const double base_w = std::max(0.0, base_half_width_m);
  const double far_w = std::max(base_w, far_half_width_m);
  const double span = std::max(kEpsilon, max_s - min_s);
  const double sign = left_side ? 1.0 : -1.0;

  std::vector<geom::Point2D> outer_edge;
  std::vector<geom::Point2D> inner_edge;
  outer_edge.reserve(sliced.size());
  inner_edge.reserve(sliced.size());
  for (std::size_t i = 0; i < sliced.size(); ++i) {
    const auto& point = sliced[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta) || !std::isfinite(point.s)) {
      continue;
    }
    const double t =
        std::min(1.0, std::max(0.0, (point.s - min_s) / span));
    const double outer = base_w + t * (far_w - base_w);
    const geom::Point2D origin{point.x, point.y};
    const double heading = PathSampleHeading(sliced, i);
    outer_edge.push_back(OffsetPoint(origin, heading, 0.0, sign * outer));
    inner_edge.push_back(OffsetPoint(origin, heading, 0.0, 0.0));
  }
  if (outer_edge.size() < 2U || inner_edge.size() < 2U) {
    return {};
  }

  geom::Polygon2D polygon;
  polygon.reserve(outer_edge.size() + inner_edge.size());
  polygon.insert(polygon.end(), outer_edge.begin(), outer_edge.end());
  polygon.insert(polygon.end(), inner_edge.rbegin(), inner_edge.rend());
  return polygon;
}

geom::Polygon2D BuildSpreadingHalfCrossing(const geom::Point2D& bumper,
                                           double heading, double length_m,
                                           double base_half_width_m,
                                           double far_half_width_m,
                                           bool left_side) {
  const double length = std::max(0.0, length_m);
  const double base_w = std::max(0.0, base_half_width_m);
  const double far_w = std::max(base_w, far_half_width_m);
  const double sign = left_side ? 1.0 : -1.0;

  geom::Polygon2D polygon;
  polygon.reserve(4);
  // Base on bumper: centerline -> outer; far edge opens outward.
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, 0.0));
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * base_w));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * far_w));
  polygon.push_back(OffsetPoint(bumper, heading, length, 0.0));
  return polygon;
}

geom::Polygon2D BuildSideCutIn(const geom::Point2D& bumper, double heading,
                               double length_m, double inner_lateral_m,
                               double outer_lateral_m, bool left_side) {
  const double length = std::max(0.0, length_m);
  const double inner = std::max(0.0, inner_lateral_m);
  const double outer = std::max(inner, outer_lateral_m);
  const double sign = left_side ? 1.0 : -1.0;
  geom::Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * inner));
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * outer));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * outer));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * inner));
  return polygon;
}

std::size_t NearestVertexIndex(const geom::Polygon2D& polygon,
                               const geom::Point2D& query) {
  std::size_t best = 0;
  double best_d = geom::SquaredDistance(polygon.front(), query);
  for (std::size_t i = 1; i < polygon.size(); ++i) {
    const double d = geom::SquaredDistance(polygon[i], query);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

// Join a body-side strip (up to the bumper) with a path-following forward
// corridor. The corridor must start at bumper-outer and end at bumper-inner
// (BuildPathSideCorridor order). Do not ConvexHull: that would erase curves.
geom::Polygon2D JoinBodyAndForwardCorridor(
    const geom::Polygon2D& body, const geom::Polygon2D& corridor,
    const geom::Point2D& bumper_outer, const geom::Point2D& bumper_inner) {
  if (corridor.size() < 4U) {
    return body;
  }
  if (body.size() < 3U) {
    return corridor;
  }

  const std::size_t n = body.size();
  const std::size_t i_inner = NearestVertexIndex(body, bumper_inner);
  const std::size_t i_outer = NearestVertexIndex(body, bumper_outer);
  if (i_inner == i_outer) {
    geom::Polygon2D out = corridor;
    out.insert(out.end(), body.begin(), body.end());
    return out;
  }

  std::size_t fwd_steps = 0;
  for (std::size_t i = i_inner; i != i_outer; i = (i + 1U) % n) {
    ++fwd_steps;
  }
  std::size_t bwd_steps = 0;
  for (std::size_t i = i_inner; i != i_outer; i = (i + n - 1U) % n) {
    ++bwd_steps;
  }
  const bool walk_fwd = fwd_steps >= bwd_steps;

  geom::Polygon2D out;
  out.reserve(body.size() + corridor.size());
  out.insert(out.end(), corridor.begin(), corridor.end());
  std::size_t i = i_inner;
  while (true) {
    i = walk_fwd ? (i + 1U) % n : (i + n - 1U) % n;
    if (i == i_outer) {
      break;
    }
    out.push_back(body[i]);
  }
  return out;
}

bool IsEgoReversing(const EgoModel& ego_model) {
  if (!ego_model.has_chassis) {
    return false;
  }
  const auto& chassis = ego_model.chassis;
  if (chassis.gear == kGearReverse) {
    return true;
  }
  // Direction can chatter at standstill; only treat BACKWARD as reverse when
  // the vehicle is actually moving.
  return chassis.direction == kDirectionBackward &&
         std::isfinite(chassis.speed_mps) &&
         chassis.speed_mps > 0.2;
}

double ClampLaneWidth(double lane_width_m, const EgoRegionMapConfig& config) {
  const double width = lane_width_m > kEpsilon ? lane_width_m
                                               : config.default_lane_width_m;
  return std::min(std::max(0.1, width), config.max_lane_width_m);
}

geom::Point2D BodyRearBumper(const VehicleBodyPose& body) {
  return OffsetPoint(body.reference, body.heading,
                     -std::max(0.0, body.rear_offset_m), 0.0);
}

// Straight box behind the tail, along the body heading. History is not used:
// a U-turn leaves the driven path beside the vehicle, and paving it sweeps a
// wedge that is no longer behind the combination.
geom::Polygon2D BuildRearBox(const geom::Point2D& bumper, double heading,
                                     double half_width_m, double length_m) {
  const double length = std::max(0.0, length_m);
  const double half_width = std::max(0.0, half_width_m);
  if (length <= kEpsilon || half_width <= kEpsilon) {
    return {};
  }
  return {OffsetPoint(bumper, heading, 0.0, half_width),
          OffsetPoint(bumper, heading, 0.0, -half_width),
          OffsetPoint(bumper, heading, -length, -half_width),
          OffsetPoint(bumper, heading, -length, half_width)};
}

bool ParseFollowVehicleId(const std::string& text, int32_t* id) {
  if (id == nullptr || text.empty() || text == "-1") {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || end == nullptr || *end != '\0') {
    return false;
  }
  *id = static_cast<int32_t>(parsed);
  return true;
}

const pnc::LeadVehicle* SelectLeadVehicleForCutIn(
    const Frame& frame) {
  const auto& input = frame.input_snapshot();
  if (!input.lead_vehicles.received ||
      frame.lead_vehicles_snapshot().lead_vehicles_size() == 0) {
    return nullptr;
  }

  const auto& lead_vehicles = frame.lead_vehicles_snapshot().lead_vehicles();
  const auto& planning = input.planning_snapshot;
  if (!planning.follow_vehicle_id.empty() &&
      planning.follow_vehicle_id != "-1") {
    for (const auto& vehicle : lead_vehicles) {
      if (std::to_string(vehicle.id()) == planning.follow_vehicle_id) {
        return &vehicle;
      }
    }
    int32_t follow_id = 0;
    if (ParseFollowVehicleId(planning.follow_vehicle_id, &follow_id)) {
      for (const auto& vehicle : lead_vehicles) {
        if (vehicle.id() == follow_id) {
          return &vehicle;
        }
      }
    }
  }

  if (lead_vehicles.size() == 1) {
    return &lead_vehicles.Get(0);
  }

  const pnc::LeadVehicle* best = nullptr;
  double best_score = std::numeric_limits<double>::infinity();
  for (const auto& vehicle : lead_vehicles) {
    if (!vehicle.has_position() || !geom::IsFinite(vehicle.position().x()) ||
        !geom::IsFinite(vehicle.position().y())) {
      continue;
    }
    const double x = vehicle.position().x();
    const double y = vehicle.position().y();
    if (x <= 0.0) {
      continue;
    }
    const double score = x * x + y * y;
    if (score < best_score) {
      best_score = score;
      best = &vehicle;
    }
  }
  return best;
}

// Clip t from [*t0, *t1] into the slab |coordinate| <= limit.
bool ClipToSlab(double start, double end, double limit, double* t0,
                double* t1) {
  const double delta = end - start;
  if (std::fabs(delta) <= kEpsilon) {
    return start >= -limit - kEpsilon && start <= limit + kEpsilon;
  }
  double enter = (-limit - start) / delta;
  double exit = (limit - start) / delta;
  if (enter > exit) {
    std::swap(enter, exit);
  }
  *t0 = std::max(*t0, enter);
  *t1 = std::min(*t1, exit);
  return *t0 <= *t1 + kEpsilon;
}

// First t in [0, 1] at which the segment enters the axis-aligned box.
bool SegmentEntersAabb(double x0, double y0, double x1, double y1,
                       double half_length, double half_width, double* t_enter) {
  double t0 = 0.0;
  double t1 = 1.0;
  if (!ClipToSlab(x0, x1, half_length, &t0, &t1) ||
      !ClipToSlab(y0, y1, half_width, &t0, &t1)) {
    return false;
  }
  if (t1 < -kEpsilon || t0 > 1.0 + kEpsilon) {
    return false;
  }
  *t_enter = std::min(1.0, std::max(0.0, t0));
  return true;
}

// Polyline the lead clip is measured on. A missing path becomes a heading ray
// so the no-path rectangle still stops at a lead the ray actually meets.
// query_end_s past the last sample is filled along the terminal attitude, the
// same continuation the front blind strip uses when a stop ends the path early.
std::vector<WorldModelTrajectoryPoint> BuildLeadQueryPath(
    const std::vector<WorldModelTrajectoryPoint>& path, const EgoState& ego,
    double query_end_s) {
  std::vector<WorldModelTrajectoryPoint> query;
  if (path.size() >= 2U) {
    query = path;
  } else {
    WorldModelTrajectoryPoint start;
    start.x = ego.loc_x;
    start.y = ego.loc_y;
    start.theta = ego.loc_heading;
    start.s = 0.0;
    WorldModelTrajectoryPoint end = start;
    ExtendPathPointToS(&end, std::max(query_end_s, start.s + 1.0));
    query.push_back(start);
    query.push_back(end);
    return query;
  }
  if (std::isfinite(query_end_s) && query.back().s + kEpsilon < query_end_s) {
    auto extended = query.back();
    ExtendPathPointToS(&extended, query_end_s);
    if (extended.s > query.back().s + kEpsilon) {
      query.push_back(extended);
    }
  }
  return query;
}

// First path-s at which the centerline enters the lead oriented box.
bool FirstPathSEnteringLeadBox(const std::vector<WorldModelTrajectoryPoint>& path,
                               const geom::Point2D& center, double heading,
                               double half_length, double half_width,
                               double* entry_s) {
  if (entry_s == nullptr || path.size() < 2U || half_length <= kEpsilon) {
    return false;
  }
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  for (std::size_t i = 0; i + 1U < path.size(); ++i) {
    const auto& a = path[i];
    const auto& b = path[i + 1U];
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.s) ||
        !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.s)) {
      continue;
    }
    const double dx0 = a.x - center.x;
    const double dy0 = a.y - center.y;
    const double dx1 = b.x - center.x;
    const double dy1 = b.y - center.y;
    const double lx0 = dx0 * cos_h + dy0 * sin_h;
    const double ly0 = -dx0 * sin_h + dy0 * cos_h;
    const double lx1 = dx1 * cos_h + dy1 * sin_h;
    const double ly1 = -dx1 * sin_h + dy1 * cos_h;
    double t = 0.0;
    if (!SegmentEntersAabb(lx0, ly0, lx1, ly1, half_length, half_width, &t)) {
      continue;
    }
    *entry_s = a.s + t * (b.s - a.s);
    return true;
  }
  return false;
}

// Bumper-to-lead gap along the trajectory this area is paved on. The gap is
// the centerline's first entry into the lead box, minus bumper s and margin.
// No entry (a U-turn lead whose box hangs behind the bumper in ego x, but
// which the path has not met) does not clamp. Lead pose is the loc-frame EM
// position used by the debug overlay.
bool LeadRearDistanceAlongTrajectory(
    const Frame& frame, const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& path, double bumper_s,
    double margin_m, double query_end_s, double* distance_m) {
  if (distance_m == nullptr) {
    return false;
  }
  const pnc::LeadVehicle* lead = SelectLeadVehicleForCutIn(frame);
  if (lead == nullptr || !lead->has_position() ||
      !geom::IsFinite(lead->position().x()) ||
      !geom::IsFinite(lead->position().y()) || !lead->has_length() ||
      lead->length() <= kEpsilon) {
    return false;
  }

  const geom::Point2D center{lead->position().x(), lead->position().y()};
  const double heading =
      lead->position().has_theta() && geom::IsFinite(lead->position().theta())
          ? lead->position().theta()
          : ego.loc_heading;
  const double half_length = 0.5 * lead->length();
  const double half_width =
      lead->has_width() && lead->width() > kEpsilon ? 0.5 * lead->width()
                                                    : 0.0;
  const auto query = BuildLeadQueryPath(path, ego, query_end_s);
  double entry_s = 0.0;
  if (!FirstPathSEnteringLeadBox(query, center, heading, half_length,
                                 half_width, &entry_s)) {
    return false;
  }
  *distance_m =
      entry_s - std::max(0.0, bumper_s) - std::max(0.0, margin_m);
  return true;
}

bool ResolveTrailerBody(const Frame& frame, const EgoRegionMapConfig& config,
                        const TrailerCollisionConfig& trailer_config,
                        const EgoState& ego, VehicleBodyPose* trailer_body,
                        double* articulation_rad) {
  if (trailer_body == nullptr || articulation_rad == nullptr) {
    return false;
  }
  (void)config;
  if (!trailer_config.enabled) {
    return false;
  }
  const auto& ego_model = frame.ego_model();
  if (!ego_model.HasChassis() || !ego_model.Chassis().trailer_jointed) {
    return false;
  }
  if (!ego_model.HasTrailerArticulation() && !ego_model.HasTrailerHeading()) {
    return false;
  }

  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const geom::Point2D hitch{
      ego.loc_x - trailer_config.tractor_rear_axle_to_hitch_m * cos_h,
      ego.loc_y - trailer_config.tractor_rear_axle_to_hitch_m * sin_h};
  const double articulation =
      ego_model.HasTrailerArticulation() ? ego_model.TrailerArticulationRad()
                                         : 0.0;
  *articulation_rad = articulation;
  const double trailer_heading =
      ego_model.HasTrailerHeading()
          ? ego_model.TrailerHeading()
          : geom::NormalizeAngle(ego.loc_heading + articulation);
  trailer_body->reference = {
      hitch.x - trailer_config.hitch_to_trailer_axle_m *
                    std::cos(trailer_heading),
      hitch.y - trailer_config.hitch_to_trailer_axle_m *
                    std::sin(trailer_heading)};
  trailer_body->heading = trailer_heading;
  trailer_body->front_offset_m = trailer_config.trailer_front_offset_m;
  trailer_body->rear_offset_m = trailer_config.trailer_rear_offset_m;
  trailer_body->half_width_m = trailer_config.trailer_half_width_m;
  return true;
}

}  // namespace

EgoRegionMapTask::EgoRegionMapTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "EgoRegionMapTask";
}

bool EgoRegionMapTask::Init() { return true; }

void EgoRegionMapTask::Reset() {}

bool EgoRegionMapTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  world_model->ego_region_map = EgoRegionMap{};
  world_model->has_ego_region_map = false;

  const auto& config = injector_->internal()->config().ego_region_map;
  if (!config.enabled) {
    world_model->ego_region_map.invalid_reason = "disabled";
    return true;
  }

  if (!frame->ego_model().HasState() || !frame->ego_model().State().valid) {
    world_model->ego_region_map.invalid_reason = "ego_state_invalid";
    return true;
  }
  const EgoState& ego = frame->ego_model().State();

  const auto& ego_geometry = injector_->internal()->config().ego_geometry;
  const auto& trailer_config = EffectiveTrailerConfig(
      frame->ego_model(), ego_geometry.trailer);
  EgoRegionMap* regions = &world_model->ego_region_map;

  VehicleBodyPose tractor;
  tractor.reference = {ego.loc_x, ego.loc_y};
  tractor.heading = ego.loc_heading;
  tractor.front_offset_m = ego_geometry.ego_front_offset_m;
  tractor.rear_offset_m = ego_geometry.ego_rear_offset_m;
  tractor.half_width_m = ego_geometry.ego_half_width_m;

  regions->tractor_polygon = geom::BuildVehicleBoxFromReference(
      tractor.reference, tractor.heading, tractor.front_offset_m,
      tractor.rear_offset_m, tractor.half_width_m);

  VehicleBodyPose trailer;
  double articulation_rad = 0.0;
  regions->has_trailer = ResolveTrailerBody(
      *frame, config, trailer_config, ego, &trailer, &articulation_rad);
  if (regions->has_trailer) {
    regions->trailer_polygon = geom::BuildVehicleBoxFromReference(
        trailer.reference, trailer.heading, trailer.front_offset_m,
        trailer.rear_offset_m, trailer.half_width_m);
    regions->articulation_angle_rad = articulation_rad;
    regions->articulation_angle_valid = true;
  }

  const geom::Point2D bumper =
      OffsetPoint(tractor.reference, tractor.heading, tractor.front_offset_m,
                  0.0);
  const double lane_width =
      ClampLaneWidth(config.default_lane_width_m, config);
  const double half_w = tractor.half_width_m;

  // 3) Front driving corridor along the planning path:
  //   - starts at the bumper (not the rear axle);
  //   - far length ahead of bumper = min(front_driving_max_s_m,
  //     timed-sample horizon travel); absolute end = bumper_s + that length.
  //     Timed samples are axle-origin — last.path_s is travel, not corridor end;
  //   - low-speed stop shortens absolute end;
  //   - lead clamp = first centerline entry into the lead box;
  //   - path shorter than far-s is extended along the last attitude.
  // Cut-in / high-risk forward reuse corridor_end_s; crossing skips lead clamp.
  const double driving_half_width =
      half_w + std::max(0.0, config.front_driving_lateral_offset_m);
  const auto& predicted_trajectory =
      frame->ego_model().PredictedTrajectory();
  std::vector<WorldModelTrajectoryPoint> driving_path;
  bool stop_on_low_speed = false;
  double stop_speed_mps = 0.0;
  if (predicted_trajectory.HasTimeTrajectory()) {
    driving_path = predicted_trajectory.SamplesAsTrajectory();
    stop_on_low_speed = true;
    stop_speed_mps = config.front_driving_stop_speed_mps;
  } else if (predicted_trajectory.HasPathGeometry()) {
    driving_path = predicted_trajectory.PathPointsAsTrajectory();
  }

  const double bumper_s = std::max(0.0, tractor.front_offset_m);
  double ahead_m = std::max(0.0, config.front_driving_max_s_m);
  if (stop_on_low_speed && driving_path.size() >= 2U &&
      std::isfinite(driving_path.front().s) &&
      std::isfinite(driving_path.back().s)) {
    const double horizon_travel =
        std::max(0.0, driving_path.back().s - driving_path.front().s);
    ahead_m = std::min(ahead_m, horizon_travel);
  }
  const double unclamped_driving_max_s = bumper_s + ahead_m;
  double driving_max_s = unclamped_driving_max_s;
  double driving_fallback_length = ahead_m;
  const double lead_margin_m = config.front_driving_lead_bound_margin_m;
  const double driving_query_end_s = unclamped_driving_max_s;
  if (config.front_driving_clamp_to_lead) {
    double lead_bound_m = 0.0;
    if (LeadRearDistanceAlongTrajectory(
            *frame, ego, driving_path, bumper_s, lead_margin_m,
            driving_query_end_s, &lead_bound_m)) {
      const double bound = std::max(0.0, lead_bound_m);
      driving_max_s = std::min(driving_max_s, bumper_s + bound);
      driving_fallback_length = std::min(driving_fallback_length, bound);
    }
  }

  double corridor_end_s = driving_max_s;
  if (stop_on_low_speed) {
    double stop_s = 0.0;
    if (FindLowSpeedStopS(driving_path, stop_speed_mps, &stop_s)) {
      corridor_end_s = std::min(corridor_end_s, stop_s);
    }
  }
  if (driving_path.size() >= 2U) {
    auto driving_slice =
        SlicePathByS(driving_path, bumper_s, corridor_end_s);
    ExtendSliceToS(&driving_slice, corridor_end_s);
    if (driving_slice.size() >= 2U) {
      regions->front_driving_area = BuildPathCorridor(
          driving_slice, driving_half_width,
          std::numeric_limits<double>::infinity(), 0.0, false);
    } else {
      const double length = std::max(0.0, corridor_end_s - bumper_s);
      regions->front_driving_area = {
          OffsetPoint(bumper, tractor.heading, 0.0, driving_half_width),
          OffsetPoint(bumper, tractor.heading, 0.0, -driving_half_width),
          OffsetPoint(bumper, tractor.heading, length, -driving_half_width),
          OffsetPoint(bumper, tractor.heading, length, driving_half_width)};
    }
  } else {
    corridor_end_s = bumper_s + driving_fallback_length;
    const double length = driving_fallback_length;
    regions->front_driving_area = {
        OffsetPoint(bumper, tractor.heading, 0.0, driving_half_width),
        OffsetPoint(bumper, tractor.heading, 0.0, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, driving_half_width)};
  }

  // 2) Front blind: ego-width strip from bumper, along path attitude.
  // Far-s is min(configured 7 m, along-trajectory gap to the lead box). A
  // braking stop does not shorten that length: when the path ends early,
  // extend along the last attitude, and search that continuation for the
  // lead. Overlap with tractor/trailer is not subtracted here;
  // ClassifyRegions drops ego_body hits before tagging blind.
  {
    std::vector<WorldModelTrajectoryPoint> blind_path;
    if (predicted_trajectory.HasPathGeometry()) {
      blind_path = predicted_trajectory.PathPointsAsTrajectory();
    } else {
      blind_path = driving_path;
    }
    double blind_length = std::max(0.0, config.front_blind_length_m);
    const double blind_query_end_s =
        blind_path.size() >= 2U
            ? std::max(blind_path.back().s, bumper_s + blind_length)
            : bumper_s + std::max(blind_length, ahead_m);
    double lead_bound_m = 0.0;
    if (LeadRearDistanceAlongTrajectory(
            *frame, ego, blind_path, bumper_s, lead_margin_m,
            blind_query_end_s, &lead_bound_m)) {
      blind_length = std::min(blind_length, std::max(0.0, lead_bound_m));
    }
    const double blind_end_s = tractor.front_offset_m + blind_length;
    if (blind_path.size() >= 2U) {
      auto blind_slice =
          SlicePathByS(blind_path, tractor.front_offset_m, blind_end_s);
      if (!blind_slice.empty() &&
          blind_slice.back().s + kEpsilon < blind_end_s) {
        auto extended = blind_slice.back();
        ExtendPathPointToS(&extended, blind_end_s);
        blind_slice.push_back(extended);
      }
      regions->front_blind_area = BuildPathCorridor(
          blind_slice, half_w, std::numeric_limits<double>::infinity(), 0.0,
          false);
    }
    if (regions->front_blind_area.size() < 4U) {
      regions->front_blind_area = {
          OffsetPoint(bumper, tractor.heading, 0.0, half_w),
          OffsetPoint(bumper, tractor.heading, 0.0, -half_w),
          OffsetPoint(bumper, tractor.heading, blind_length, -half_w),
          OffsetPoint(bumper, tractor.heading, blind_length, half_w)};
    }
  }

  // 4) Rear box: straight back from the tail along the body heading, width
  // = ego + left + right lanes, length = history_retain_length_m. Not paved
  // on history — a U-turn would swing that corridor out to the side. With a
  // trailer the tail and heading are the trailer's, so the box stays behind
  // the combination. Reverse is not a live "behind ego" ROI.
  const double rear_half_width =
      0.5 * config.rear_lane_count * lane_width;
  const double rear_length = std::max(
      0.0, injector_->internal()->config().world_model.history_retain_length_m);
  if (!IsEgoReversing(frame->ego_model())) {
    if (regions->has_trailer) {
      regions->ego_rear_area = BuildRearBox(BodyRearBumper(trailer),
                                            trailer.heading, rear_half_width,
                                            rear_length);
    } else {
      regions->ego_rear_area = BuildRearBox(BodyRearBumper(tractor),
                                            tractor.heading, rear_half_width,
                                            rear_length);
    }
  }

  // 5/6) Wide side bands; 7/8) high-risk body strips. Trailer pose valid →
  // merge tractor + trailer. Both families are flush at the tail (no rear
  // extend past the combination/tractor rear bumper). Wide bands use
  // side_longitudinal_extend_m ahead of the bumper (0 = bumper flush).
  // High-risk body is bumper-flush, with the forward cap paved later along
  // the planning path.
  const double side_outer =
      half_w + config.side_adjacent_lane_count * lane_width;
  const double high_risk_outer = half_w + config.high_risk_lateral_m;
  const double side_lon_extend = config.side_longitudinal_extend_m;
  const double high_risk_front = config.high_risk_front_extend_m;
  const double high_risk_rear = config.high_risk_rear_extend_m;
  auto BuildSide = [&](bool left, double tractor_front_extend,
                       double tractor_rear_extend, double trailer_front_extend,
                       double trailer_rear_extend, double outer,
                       geom::Polygon2D* out) {
    const double sign = left ? 1.0 : -1.0;
    const double inner = sign * half_w;
    const double outer_lat = sign * outer;
    geom::Polygon2D tractor_strip = BuildLateralStrip(
        tractor, tractor_front_extend, tractor_rear_extend, inner, outer_lat);
    if (!regions->has_trailer) {
      *out = std::move(tractor_strip);
      return;
    }
    const double trailer_inner = sign * trailer.half_width_m;
    const double trailer_outer =
        sign * (trailer.half_width_m + (outer - half_w));
    geom::Polygon2D trailer_strip = BuildLateralStrip(
        trailer, trailer_front_extend, trailer_rear_extend, trailer_inner,
        trailer_outer);
    *out = MergeTwoPolygons(tractor_strip, trailer_strip);
  };

  BuildSide(true, side_lon_extend, 0.0, side_lon_extend, 0.0, side_outer,
            &regions->ego_left_area);
  BuildSide(false, side_lon_extend, 0.0, side_lon_extend, 0.0, side_outer,
            &regions->ego_right_area);
  geom::Polygon2D left_high_risk_body;
  geom::Polygon2D right_high_risk_body;
  BuildSide(true, 0.0, high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
            &left_high_risk_body);
  BuildSide(false, 0.0, high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
            &right_high_risk_body);

  // 9–12) Cut-in shares driving far-s (bumper+horizon / lead / stop).
  // Crossing keeps bumper+horizon and planning stop, no lead clamp.
  // Crossing is a spreading funnel; cut-in is a constant-width band.
  const double side_start_s = tractor.front_offset_m;
  const double cut_in_end_s = corridor_end_s;
  const double cut_in_length = std::max(0.0, cut_in_end_s - side_start_s);

  double crossing_end_s = unclamped_driving_max_s;
  if (stop_on_low_speed) {
    double stop_s = 0.0;
    if (FindLowSpeedStopS(driving_path, stop_speed_mps, &stop_s)) {
      crossing_end_s = std::min(crossing_end_s, stop_s);
    }
  }
  const double crossing_length =
      std::max(0.0, crossing_end_s - side_start_s);

  std::vector<WorldModelTrajectoryPoint> side_path;
  if (predicted_trajectory.HasPathGeometry()) {
    side_path = predicted_trajectory.PathPointsAsTrajectory();
  } else {
    side_path = driving_path;
  }
  ExtendSliceToS(
      &side_path,
      std::max(crossing_end_s, std::max(cut_in_end_s, corridor_end_s)));

  const double crossing_v_mps =
      std::max(0.0, config.crossing_max_speed_kph) * kKphToMps;
  const double crossing_base = driving_half_width;
  const double crossing_far =
      crossing_base + crossing_v_mps * config.crossing_ttc_sec;
  const double cut_in_outer =
      half_w + config.cut_in_adjacent_lane_count * lane_width;

  if (crossing_length > kEpsilon) {
    regions->left_crossing_area = BuildSpreadingPathHalfCrossing(
        side_path, side_start_s, crossing_end_s, crossing_base, crossing_far,
        true);
    regions->right_crossing_area = BuildSpreadingPathHalfCrossing(
        side_path, side_start_s, crossing_end_s, crossing_base, crossing_far,
        false);
    if (regions->left_crossing_area.size() < 4U) {
      regions->left_crossing_area = BuildSpreadingHalfCrossing(
          bumper, tractor.heading, crossing_length, crossing_base,
          crossing_far, true);
    }
    if (regions->right_crossing_area.size() < 4U) {
      regions->right_crossing_area = BuildSpreadingHalfCrossing(
          bumper, tractor.heading, crossing_length, crossing_base,
          crossing_far, false);
    }
  }

  if (cut_in_length > kEpsilon) {
    regions->left_front_cut_in_area = BuildPathSideCorridor(
        side_path, half_w, cut_in_outer, side_start_s, cut_in_end_s, true);
    regions->right_front_cut_in_area = BuildPathSideCorridor(
        side_path, half_w, cut_in_outer, side_start_s, cut_in_end_s, false);
    if (regions->left_front_cut_in_area.size() < 4U) {
      regions->left_front_cut_in_area = BuildSideCutIn(
          bumper, tractor.heading, cut_in_length, half_w, cut_in_outer, true);
    }
    if (regions->right_front_cut_in_area.size() < 4U) {
      regions->right_front_cut_in_area = BuildSideCutIn(
          bumper, tractor.heading, cut_in_length, half_w, cut_in_outer,
          false);
    }
  }

  // High-risk forward cap: follow the same path attitude as driving/cut-in,
  // but only up to high_risk_front_extend_m past the bumper, and never past
  // corridor_end_s (planning stop / along-trajectory lead entry / max_s).
  const double high_risk_start_s = tractor.front_offset_m;
  const double high_risk_end_s =
      std::min(high_risk_start_s + high_risk_front, corridor_end_s);
  const double high_risk_front_length =
      std::max(0.0, high_risk_end_s - high_risk_start_s);
  auto FinishHighRisk = [&](bool left, geom::Polygon2D body) {
    geom::Polygon2D forward;
    if (high_risk_front_length > kEpsilon) {
      forward = BuildPathSideCorridor(side_path, half_w, high_risk_outer,
                                      high_risk_start_s, high_risk_end_s, left);
      if (forward.size() < 4U) {
        const double sign = left ? 1.0 : -1.0;
        forward = {
            OffsetPoint(bumper, tractor.heading, 0.0, sign * high_risk_outer),
            OffsetPoint(bumper, tractor.heading, high_risk_front_length,
                        sign * high_risk_outer),
            OffsetPoint(bumper, tractor.heading, high_risk_front_length,
                        sign * half_w),
            OffsetPoint(bumper, tractor.heading, 0.0, sign * half_w)};
      }
    }
    const double sign = left ? 1.0 : -1.0;
    return JoinBodyAndForwardCorridor(
        body, forward,
        OffsetPoint(bumper, tractor.heading, 0.0, sign * high_risk_outer),
        OffsetPoint(bumper, tractor.heading, 0.0, sign * half_w));
  };
  regions->ego_left_high_risk_area =
      FinishHighRisk(true, std::move(left_high_risk_body));
  regions->ego_right_high_risk_area =
      FinishHighRisk(false, std::move(right_high_risk_body));

  regions->valid = regions->HasBody();
  world_model->has_ego_region_map = regions->valid;
  if (!regions->valid) {
    regions->invalid_reason = "empty_body";
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
