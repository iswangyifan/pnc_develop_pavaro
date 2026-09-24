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

template <typename PointT>
geom::Polygon2D BuildPathCorridor(const std::vector<PointT>& points,
                                  double half_width_m, double max_s_m,
                                  double stop_speed_mps, bool stop_on_low_speed) {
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
    const double heading = PathSampleHeading(points, i);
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

// Last path-s included by BuildPathCorridor (max_s clip and optional stop).
template <typename PointT>
double EffectivePathEndS(const std::vector<PointT>& points, double max_s_m,
                         double stop_speed_mps, bool stop_on_low_speed) {
  const double max_s = std::max(0.0, max_s_m);
  if (points.size() < 2U) {
    return max_s;
  }

  bool saw_motion = false;
  double last_s = 0.0;
  bool have_s = false;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta) || !std::isfinite(point.s)) {
      continue;
    }
    if (point.s > max_s + kEpsilon) {
      return max_s;
    }
    if (stop_on_low_speed) {
      if (point.v > stop_speed_mps) {
        saw_motion = true;
      } else if (saw_motion || i > 0U) {
        break;
      }
    }
    last_s = point.s;
    have_s = true;
  }
  if (!have_s) {
    return max_s;
  }
  return std::min(last_s, max_s);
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

// History is stored in world / UTM. Region polygons overlap obstacles in loc.
// Convert each history point into the current loc frame before paving the rear
// corridor.
std::vector<WorldModelHistoryPoint> HistoryPointsToLocFrame(
    const std::vector<WorldModelHistoryPoint>& world_points,
    const EgoState& ego) {
  std::vector<WorldModelHistoryPoint> loc_points;
  if (!geom::IsFinite(ego.world_x) || !geom::IsFinite(ego.world_y) ||
      !geom::IsFinite(ego.world_heading) || !geom::IsFinite(ego.loc_x) ||
      !geom::IsFinite(ego.loc_y) || !geom::IsFinite(ego.loc_heading)) {
    return loc_points;
  }

  const double cos_w = std::cos(ego.world_heading);
  const double sin_w = std::sin(ego.world_heading);
  const double cos_l = std::cos(ego.loc_heading);
  const double sin_l = std::sin(ego.loc_heading);
  loc_points.reserve(world_points.size());
  for (const auto& world_point : world_points) {
    if (!std::isfinite(world_point.x) || !std::isfinite(world_point.y) ||
        !std::isfinite(world_point.theta)) {
      continue;
    }
    const double dx = world_point.x - ego.world_x;
    const double dy = world_point.y - ego.world_y;
    const double veh_x = dx * cos_w + dy * sin_w;
    const double veh_y = -dx * sin_w + dy * cos_w;
    WorldModelHistoryPoint loc_point = world_point;
    loc_point.x = ego.loc_x + veh_x * cos_l - veh_y * sin_l;
    loc_point.y = ego.loc_y + veh_x * sin_l + veh_y * cos_l;
    loc_point.theta =
        geom::NormalizeAngle(world_point.theta - ego.world_heading +
                             ego.loc_heading);
    loc_points.push_back(loc_point);
  }
  return loc_points;
}

geom::Point2D BodyRearBumper(const VehicleBodyPose& body) {
  return OffsetPoint(body.reference, body.heading,
                     -std::max(0.0, body.rear_offset_m), 0.0);
}

double AlongHeading(const geom::Point2D& point, const geom::Point2D& origin,
                    double heading) {
  return (point.x - origin.x) * std::cos(heading) +
         (point.y - origin.y) * std::sin(heading);
}

// Keep history that is already behind the bumper, then append the bumper so
// the corridor's near edge sits on the trailer/tractor tail.
std::vector<WorldModelHistoryPoint> ClipHistoryBehindBumper(
    const std::vector<WorldModelHistoryPoint>& loc_history,
    const geom::Point2D& bumper, double heading) {
  std::vector<WorldModelHistoryPoint> clipped;
  clipped.reserve(loc_history.size() + 1U);
  for (const auto& point : loc_history) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    if (AlongHeading({point.x, point.y}, bumper, heading) < -kEpsilon) {
      clipped.push_back(point);
    }
  }
  WorldModelHistoryPoint tail = {};
  tail.x = bumper.x;
  tail.y = bumper.y;
  tail.theta = heading;
  clipped.push_back(tail);
  return clipped;
}

geom::Polygon2D BuildRearFallbackBox(const geom::Point2D& bumper, double heading,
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

double LongitudinalS(const geom::Point2D& point, const EgoState& ego) {
  const double dx = point.x - ego.loc_x;
  const double dy = point.y - ego.loc_y;
  return dx * std::cos(ego.loc_heading) + dy * std::sin(ego.loc_heading);
}

const pnc::LeadVehicle* SelectLeadVehicleForCutIn(
    const InputSnapshot& input) {
  if (!input.lead_vehicles.received ||
      input.lead_vehicles_snapshot.lead_vehicles_size() == 0) {
    return nullptr;
  }

  const auto& lead_vehicles = input.lead_vehicles_snapshot.lead_vehicles();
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

// Distance from ego bumper to the rear-most point of the lead box along ego
// heading. Lead pose is the loc-frame EM position used by debug overlay.
bool LeadRearDistanceFromBumper(const InputSnapshot& input, const EgoState& ego,
                                double ego_front_offset_m, double margin_m,
                                double* distance_m) {
  if (distance_m == nullptr) {
    return false;
  }
  const pnc::LeadVehicle* lead = SelectLeadVehicleForCutIn(input);
  if (lead == nullptr || !lead->has_position() ||
      !geom::IsFinite(lead->position().x()) ||
      !geom::IsFinite(lead->position().y())) {
    return false;
  }

  const geom::Point2D center{lead->position().x(), lead->position().y()};
  double min_s = LongitudinalS(center, ego);
  const double heading =
      lead->position().has_theta() && geom::IsFinite(lead->position().theta())
          ? lead->position().theta()
          : ego.loc_heading;
  if (lead->has_length() && lead->length() > kEpsilon) {
    const double half_length = 0.5 * lead->length();
    const double half_width =
        lead->has_width() && lead->width() > kEpsilon ? 0.5 * lead->width()
                                                      : 0.0;
    const auto box =
        geom::BuildOrientedBox(center, heading, half_length, half_width);
    for (const auto& point : box) {
      min_s = std::min(min_s, LongitudinalS(point, ego));
    }
  }

  *distance_m = min_s - std::max(0.0, ego_front_offset_m) -
                std::max(0.0, margin_m);
  return true;
}

bool ResolveTrailerBody(const Frame& frame, const EgoRegionMapConfig& config,
                        const TrailerCollisionConfig& trailer_config,
                        const EgoState& ego, VehicleBodyPose* trailer_body,
                        double* articulation_rad) {
  if (trailer_body == nullptr || articulation_rad == nullptr) {
    return false;
  }
  if (!trailer_config.enabled) {
    return false;
  }
  const auto& input = frame.input_snapshot();
  const auto& trailer = input.trailer_detection_snapshot;
  const auto& topic = input.trailer_detection;
  if (!trailer.valid() || !topic.received || !geom::IsFinite(trailer.theta())) {
    return false;
  }
  if (frame.timestamp_sec() - topic.last_receive_time_sec >
      config.trailer_freshness_sec) {
    return false;
  }

  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const geom::Point2D hitch{
      ego.loc_x - trailer_config.tractor_rear_axle_to_hitch_m * cos_h,
      ego.loc_y - trailer_config.tractor_rear_axle_to_hitch_m * sin_h};
  *articulation_rad = trailer.theta();
  const double trailer_heading =
      geom::NormalizeAngle(ego.loc_heading + trailer.theta());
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
  const auto& trailer_config = ego_geometry.trailer;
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

  // 3) Front driving along planning path (stop early if trajectory stops).
  // When a lead is present, cap at the lead rear so vehicles already past
  // the lead stay outside this ROI. Cut-in reuses the same corridor_end_s.
  const double driving_half_width =
      half_w + std::max(0.0, config.front_driving_lateral_offset_m);
  const auto& predicted_trajectory =
      frame->ego_model().PredictedTrajectory();
  const double unclamped_driving_max_s =
      std::max(0.0, config.front_driving_max_s_m);
  double driving_max_s = unclamped_driving_max_s;
  double driving_fallback_length = unclamped_driving_max_s;
  if (config.front_driving_clamp_to_lead) {
    double lead_bound_m = 0.0;
    if (LeadRearDistanceFromBumper(frame->input_snapshot(), ego,
                                   tractor.front_offset_m,
                                   config.front_driving_lead_bound_margin_m,
                                   &lead_bound_m)) {
      const double bound = std::max(0.0, lead_bound_m);
      driving_max_s =
          std::min(driving_max_s, tractor.front_offset_m + bound);
      driving_fallback_length = std::min(driving_fallback_length, bound);
    }
  }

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

  double corridor_end_s = driving_max_s;
  if (driving_path.size() >= 2U) {
    corridor_end_s = EffectivePathEndS(driving_path, driving_max_s,
                                       stop_speed_mps, stop_on_low_speed);
    regions->front_driving_area = BuildPathCorridor(
        driving_path, driving_half_width, corridor_end_s, 0.0, false);
  } else {
    corridor_end_s = tractor.front_offset_m + driving_fallback_length;
    const double length = driving_fallback_length;
    regions->front_driving_area = {
        OffsetPoint(bumper, tractor.heading, 0.0, driving_half_width),
        OffsetPoint(bumper, tractor.heading, 0.0, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, driving_half_width)};
  }

  // 2) Front blind: ego-width strip from bumper, along path attitude.
  // Far-s is min(configured 7 m, bumper-to-lead-rear). Overlap with
  // tractor/trailer is not subtracted here; ClassifyRegions drops ego_body
  // hits before tagging blind. Does not inherit driving stop clip.
  {
    std::vector<WorldModelTrajectoryPoint> blind_path;
    if (predicted_trajectory.HasPathGeometry()) {
      blind_path = predicted_trajectory.PathPointsAsTrajectory();
    } else {
      blind_path = driving_path;
    }
    double blind_length = std::max(0.0, config.front_blind_length_m);
    double lead_bound_m = 0.0;
    if (LeadRearDistanceFromBumper(frame->input_snapshot(), ego,
                                   tractor.front_offset_m,
                                   config.front_driving_lead_bound_margin_m,
                                   &lead_bound_m)) {
      blind_length = std::min(blind_length, std::max(0.0, lead_bound_m));
    }
    if (blind_path.size() >= 2U) {
      regions->front_blind_area = BuildPathCorridor(
          SlicePathByS(blind_path, tractor.front_offset_m,
                       tractor.front_offset_m + blind_length),
          half_w, std::numeric_limits<double>::infinity(), 0.0, false);
    }
    if (regions->front_blind_area.size() < 4U) {
      regions->front_blind_area = {
          OffsetPoint(bumper, tractor.heading, 0.0, half_w),
          OffsetPoint(bumper, tractor.heading, 0.0, -half_w),
          OffsetPoint(bumper, tractor.heading, blind_length, -half_w),
          OffsetPoint(bumper, tractor.heading, blind_length, half_w)};
    }
  }

  // 4) Rear corridor, width = ego+left+right lanes. History stays in world
  // for debug; the corridor is paved in loc. Reverse freezes history, so the
  // band is not a live "behind ego" ROI — leave it empty until forward
  // motion resumes. Tractor-only: pave along tractor history from the
  // current pose. With a trailer: start at the trailer tail (along trailer
  // heading) so rear-fast ROI sits behind the combination, not the tractor.
  const double rear_half_width =
      0.5 * config.rear_lane_count * lane_width;
  if (!IsEgoReversing(frame->ego_model())) {
    if (regions->has_trailer) {
      const geom::Point2D trailer_tail = BodyRearBumper(trailer);
      std::vector<WorldModelHistoryPoint> rear_path;
      if (world_model->HasEgoHistoryPath()) {
        rear_path = ClipHistoryBehindBumper(
            HistoryPointsToLocFrame(
                world_model->QueryEgoHistoryPath().points, ego),
            trailer_tail, trailer.heading);
      }
      if (rear_path.size() >= 2U) {
        regions->ego_rear_area = BuildPathCorridor(
            rear_path, rear_half_width,
            std::numeric_limits<double>::infinity(), 0.0, false);
      }
      if (regions->ego_rear_area.size() < 4U) {
        const double fallback_len = std::max(
            0.0, injector_->internal()
                     ->config()
                     .world_model.history_retain_length_m);
        regions->ego_rear_area = BuildRearFallbackBox(
            trailer_tail, trailer.heading, rear_half_width, fallback_len);
      }
    } else if (world_model->HasEgoHistoryPath()) {
      const auto loc_history = HistoryPointsToLocFrame(
          world_model->QueryEgoHistoryPath().points, ego);
      regions->ego_rear_area = BuildPathCorridor(
          loc_history, rear_half_width,
          std::numeric_limits<double>::infinity(), 0.0, false);
    }
  }

  // 5/6) Wide side bands; 7/8) high-risk body strips. Trailer pose valid →
  // merge tractor + trailer. Wide bands: tractor-only uses
  // side_longitudinal_extend_m front and rear; with trailer the trailer strip
  // is flush with the trailer tail. High-risk body is bumper-flush; the
  // forward cap is paved later along the planning path.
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

  BuildSide(true, side_lon_extend, side_lon_extend, side_lon_extend, 0.0,
            side_outer, &regions->ego_left_area);
  BuildSide(false, side_lon_extend, side_lon_extend, side_lon_extend, 0.0,
            side_outer, &regions->ego_right_area);
  geom::Polygon2D left_high_risk_body;
  geom::Polygon2D right_high_risk_body;
  BuildSide(true, 0.0, high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
            &left_high_risk_body);
  BuildSide(false, 0.0, high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
            &right_high_risk_body);

  // 9–12) Cut-in shares the driving far-s (max_s / lead rear / planning
  // stop). Crossing keeps the same path attitude and planning stop, but
  // does not clamp to the lead rear (max_s / planning stop only).
  // Crossing is a spreading funnel (centerline → outer); cut-in is a
  // constant-width adjacent band.
  const double side_start_s = tractor.front_offset_m;
  const double cut_in_end_s = corridor_end_s;
  const double cut_in_length = std::max(0.0, cut_in_end_s - side_start_s);

  double crossing_end_s = unclamped_driving_max_s;
  if (driving_path.size() >= 2U) {
    crossing_end_s = EffectivePathEndS(driving_path, unclamped_driving_max_s,
                                       stop_speed_mps, stop_on_low_speed);
  } else {
    crossing_end_s = tractor.front_offset_m + unclamped_driving_max_s;
  }
  const double crossing_length =
      std::max(0.0, crossing_end_s - side_start_s);

  std::vector<WorldModelTrajectoryPoint> side_path;
  if (predicted_trajectory.HasPathGeometry()) {
    side_path = predicted_trajectory.PathPointsAsTrajectory();
  } else {
    side_path = driving_path;
  }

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
  // corridor_end_s (planning stop / lead clamp / max_s).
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
