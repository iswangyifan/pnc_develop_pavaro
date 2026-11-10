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
// pnc::GearPosition::GEAR_R / pnc::Direction::BACKWARD
constexpr uint32_t kGearReverse = 2;
constexpr uint32_t kDirectionBackward = 1;
// Bumper-corner ribbons (high-risk forward hat + crossing).
constexpr double kRibbonSegmentLengthM = 2.0;
constexpr double kRibbonSampleStepM = 0.5;

struct VehicleBodyPose {
  geom::Point2D reference;
  double heading = 0.0;
  double front_offset_m = 0.0;
  double rear_offset_m = 0.0;
  double half_width_m = 0.0;
};

template <typename PointT>
bool IsFinitePoseXYTheta(const PointT& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.theta);
}

template <typename PointT>
bool IsFinitePose(const PointT& point) {
  return IsFinitePoseXYTheta(point) && std::isfinite(point.s);
}

geom::Point2D OffsetPoint(const geom::Point2D& origin, double heading,
                          double longitudinal, double lateral) {
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  return {origin.x + longitudinal * cos_h - lateral * sin_h,
          origin.y + longitudinal * sin_h + lateral * cos_h};
}

geom::Polygon2D BodyPolygon(const VehicleBodyPose& body) {
  return geom::BuildVehicleBoxFromReference(
      body.reference, body.heading, body.front_offset_m, body.rear_offset_m,
      body.half_width_m);
}

geom::Polygon2D BuildLateralStrip(const VehicleBodyPose& body,
                                  double front_extend_m, double rear_extend_m,
                                  double inner_lateral_m,
                                  double outer_lateral_m) {
  const double front = std::max(0.0, body.front_offset_m) + front_extend_m;
  const double rear = std::max(0.0, body.rear_offset_m) + rear_extend_m;
  return {OffsetPoint(body.reference, body.heading, front, outer_lateral_m),
          OffsetPoint(body.reference, body.heading, front, inner_lateral_m),
          OffsetPoint(body.reference, body.heading, -rear, inner_lateral_m),
          OffsetPoint(body.reference, body.heading, -rear, outer_lateral_m)};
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

// Continue a path sample to target_s along its attitude. A braking stop ends
// the predicted path early; the front blind strip still needs its full length.
template <typename PointT>
void ExtendPathPointToS(PointT* point, double target_s) {
  if (point == nullptr || !std::isfinite(point->s) ||
      !std::isfinite(target_s)) {
    return;
  }
  const double ds = target_s - point->s;
  if (ds <= kEpsilon || !IsFinitePoseXYTheta(*point)) {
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
    slice->push_back(std::move(extended));
  }
}

// Unbuffered tractor occupancy swept along axle-origin poses up to max_s.
// Densifies each segment via BuildCornerSampledSweptBox, then ConvexHull.
template <typename PointT>
geom::Polygon2D BuildTractorOccupancySweep(const std::vector<PointT>& path,
                                           double front_offset_m,
                                           double rear_offset_m,
                                           double half_width_m, double max_s_m) {
  const double half_w = std::max(0.0, half_width_m);
  const double front = std::max(0.0, front_offset_m);
  const double rear = std::max(0.0, rear_offset_m);
  if (path.empty() || half_w <= kEpsilon || !std::isfinite(max_s_m)) {
    return {};
  }

  std::vector<PointT> poses;
  poses.reserve(path.size() + 1U);
  for (const auto& point : path) {
    if (!IsFinitePose(point)) {
      continue;
    }
    if (point.s > max_s_m + kEpsilon) {
      if (poses.empty()) {
        continue;
      }
      poses.push_back(InterpolatePathPointAtS(poses.back(), point, max_s_m));
      break;
    }
    poses.push_back(point);
  }
  if (poses.empty()) {
    return {};
  }
  ExtendSliceToS(&poses, max_s_m);
  if (poses.size() == 1U) {
    return geom::BuildVehicleBoxFromReference(
        geom::Point2D{poses.front().x, poses.front().y}, poses.front().theta,
        front, rear, half_w);
  }

  std::vector<geom::Point2D> corners;
  corners.reserve(poses.size() * 8U);
  for (std::size_t i = 0; i + 1U < poses.size(); ++i) {
    const geom::Pose2D start{{poses[i].x, poses[i].y}, poses[i].theta};
    const geom::Pose2D end{{poses[i + 1U].x, poses[i + 1U].y},
                           poses[i + 1U].theta};
    auto segment = geom::BuildCornerSampledSweptBox(start, end, front, rear,
                                                    half_w);
    corners.insert(corners.end(), segment.begin(), segment.end());
  }
  return geom::ConvexHull(std::move(corners));
}

geom::Polygon2D BuildTractorOccupancySweepAlongHeading(
    const geom::Point2D& reference, double heading, double front_offset_m,
    double rear_offset_m, double half_width_m, double travel_m) {
  WorldModelTrajectoryPoint start;
  start.x = reference.x;
  start.y = reference.y;
  start.theta = heading;
  start.kappa = 0.0;
  start.s = 0.0;
  std::vector<WorldModelTrajectoryPoint> path{start};
  const double travel = std::max(0.0, travel_m);
  if (travel > kEpsilon) {
    auto end = start;
    ExtendPathPointToS(&end, travel);
    path.push_back(end);
  }
  return BuildTractorOccupancySweep(path, front_offset_m, rear_offset_m,
                                    half_width_m, travel);
}

// Path sweep when try_path; always falls back to heading ray if result < 3.
geom::Polygon2D BuildOccupancyWithHeadingFallback(
    const std::vector<WorldModelTrajectoryPoint>& path,
    const VehicleBodyPose& body, double half_width_m, double travel_m,
    bool try_path) {
  geom::Polygon2D polygon;
  if (try_path && !path.empty()) {
    polygon = BuildTractorOccupancySweep(path, body.front_offset_m,
                                         body.rear_offset_m, half_width_m,
                                         travel_m);
  }
  if (polygon.size() < 3U) {
    polygon = BuildTractorOccupancySweepAlongHeading(
        body.reference, body.heading, body.front_offset_m, body.rear_offset_m,
        half_width_m, std::max(0.0, travel_m));
  }
  return polygon;
}

// Pose on path at target_s (clamped to path span, extended along last attitude
// when target_s is past the last sample).
template <typename PointT>
bool PoseAtS(const std::vector<PointT>& path, double target_s, PointT* out) {
  if (out == nullptr || path.empty() || !std::isfinite(target_s)) {
    return false;
  }
  if (path.size() == 1U || target_s >= path.back().s - kEpsilon) {
    *out = path.back();
    ExtendPathPointToS(out, target_s);
    return IsFinitePoseXYTheta(*out);
  }
  if (target_s <= path.front().s + kEpsilon) {
    *out = path.front();
    return true;
  }
  for (std::size_t i = 0; i + 1U < path.size(); ++i) {
    const PointT& a = path[i];
    const PointT& b = path[i + 1U];
    if (target_s > b.s + kEpsilon) {
      continue;
    }
    *out = InterpolatePathPointAtS(a, b, target_s);
    return true;
  }
  *out = path.back();
  return true;
}

// Bumper-corner side ribbons: inner rides driving outer contour. Each ~2m
// chunk is densified then ConvexHull'd so parts stay simple/convex; classify
// ORs them. Used by high-risk forward hat and crossing.
template <typename PointT>
std::vector<geom::Polygon2D> BuildBumperCornerRibbonSegments(
    const std::vector<PointT>& path, double front_offset_m,
    double inner_lateral_m, double outer_lateral_m, double travel_m,
    bool left_side, double segment_length_m = kRibbonSegmentLengthM) {
  std::vector<geom::Polygon2D> parts;
  const double travel = std::max(0.0, travel_m);
  if (travel <= kEpsilon || path.empty()) {
    return parts;
  }
  const double inner = std::max(0.0, inner_lateral_m);
  const double outer = std::max(inner, outer_lateral_m);
  const double front = std::max(0.0, front_offset_m);
  const double sign = left_side ? 1.0 : -1.0;
  const double seg =
      segment_length_m > kEpsilon ? segment_length_m : kRibbonSegmentLengthM;

  std::vector<PointT> extended = path;
  ExtendSliceToS(&extended, travel);
  parts.reserve(static_cast<std::size_t>(std::ceil(travel / seg)) + 1U);

  for (double s0 = 0.0; s0 + kEpsilon < travel; s0 += seg) {
    const double s1 = std::min(travel, s0 + seg);
    const int sample_count = std::max(
        1, static_cast<int>(std::ceil((s1 - s0) / kRibbonSampleStepM)));
    std::vector<geom::Point2D> corners;
    corners.reserve(static_cast<std::size_t>(sample_count + 1) * 2U);
    for (int i = 0; i <= sample_count; ++i) {
      const double s = (i == sample_count)
                           ? s1
                           : std::min(s1, s0 + kRibbonSampleStepM *
                                                   static_cast<double>(i));
      PointT pose;
      if (!PoseAtS(extended, s, &pose)) {
        continue;
      }
      const geom::Point2D origin{pose.x, pose.y};
      corners.push_back(OffsetPoint(origin, pose.theta, front, sign * outer));
      corners.push_back(OffsetPoint(origin, pose.theta, front, sign * inner));
    }
    if (corners.size() < 3U) {
      continue;
    }
    auto hull = geom::ConvexHull(std::move(corners));
    if (hull.size() >= 3U) {
      parts.push_back(std::move(hull));
    }
  }
  return parts;
}

// Outer lateral for a ribbon hugging driving: driving_half + added − offset
// already baked into driving_half (never narrower than driving outer).
double ContourAwareOuterLateral(double driving_half_width_m,
                                double added_lateral_m,
                                double front_driving_offset_m) {
  return std::max(driving_half_width_m,
                  driving_half_width_m + added_lateral_m -
                      std::max(0.0, front_driving_offset_m));
}

geom::Polygon2D HeadingAlignedRibbonBox(const geom::Point2D& bumper,
                                        double heading, double travel_m,
                                        double inner_lateral_m,
                                        double outer_lateral_m, bool left) {
  const double sign = left ? 1.0 : -1.0;
  return {OffsetPoint(bumper, heading, 0.0, sign * outer_lateral_m),
          OffsetPoint(bumper, heading, travel_m, sign * outer_lateral_m),
          OffsetPoint(bumper, heading, travel_m, sign * inner_lateral_m),
          OffsetPoint(bumper, heading, 0.0, sign * inner_lateral_m)};
}

void AppendBumperCornerRibbon(
    const std::vector<WorldModelTrajectoryPoint>& ribbon_path,
    const geom::Point2D& bumper, double heading, double front_offset_m,
    double travel_m, double inner_lateral_m, double outer_lateral_m, bool left,
    std::vector<geom::Polygon2D>* out) {
  if (out == nullptr || travel_m <= kEpsilon) {
    return;
  }
  auto parts = BuildBumperCornerRibbonSegments(
      ribbon_path, front_offset_m, inner_lateral_m, outer_lateral_m, travel_m,
      left);
  if (parts.empty()) {
    parts.push_back(HeadingAlignedRibbonBox(bumper, heading, travel_m,
                                            inner_lateral_m, outer_lateral_m,
                                            left));
  }
  out->insert(out->end(), std::make_move_iterator(parts.begin()),
              std::make_move_iterator(parts.end()));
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

// One convex strip per rigid body (tractor, optional trailer). Hitch bay stays
// open — classify ORs the parts instead of joining through the notch.
void BuildBodySideStrips(const VehicleBodyPose& tractor,
                         const VehicleBodyPose& trailer, bool has_trailer,
                         bool left, double tractor_front_extend,
                         double tractor_rear_extend,
                         double trailer_front_extend,
                         double trailer_rear_extend, double outer_from_half_w,
                         double tractor_half_w,
                         std::vector<geom::Polygon2D>* out) {
  if (out == nullptr) {
    return;
  }
  out->clear();
  const double sign = left ? 1.0 : -1.0;
  geom::Polygon2D tractor_strip = BuildLateralStrip(
      tractor, tractor_front_extend, tractor_rear_extend, sign * tractor_half_w,
      sign * outer_from_half_w);
  if (tractor_strip.size() >= 4U) {
    out->push_back(std::move(tractor_strip));
  }
  if (!has_trailer) {
    return;
  }
  const double trailer_outer =
      trailer.half_width_m + (outer_from_half_w - tractor_half_w);
  geom::Polygon2D trailer_strip = BuildLateralStrip(
      trailer, trailer_front_extend, trailer_rear_extend,
      sign * trailer.half_width_m, sign * trailer_outer);
  if (trailer_strip.size() >= 4U) {
    out->push_back(std::move(trailer_strip));
  }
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

// Prefer planning follow_vehicle_id; else sole lead; else nearest ahead in ego x.
const pnc::LeadVehicle* SelectLeadVehicle(const Frame& frame) {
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
    ExtendSliceToS(&query, query_end_s);
    return query;
  }
  WorldModelTrajectoryPoint start;
  start.x = ego.loc_x;
  start.y = ego.loc_y;
  start.theta = ego.loc_heading;
  start.s = 0.0;
  query.push_back(start);
  auto end = start;
  ExtendPathPointToS(&end, std::max(query_end_s, start.s + 1.0));
  query.push_back(end);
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
    if (!IsFinitePose(a) || !IsFinitePose(b)) {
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
// No entry does not clamp. Lead pose is the loc-frame EM position.
bool LeadRearDistanceAlongTrajectory(
    const Frame& frame, const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& path, double bumper_s,
    double margin_m, double query_end_s, double* distance_m) {
  if (distance_m == nullptr) {
    return false;
  }
  const pnc::LeadVehicle* lead = SelectLeadVehicle(frame);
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

std::vector<WorldModelTrajectoryPoint> LoadDrivingPath(
    const EgoPredictedTrajectory& predicted) {
  if (predicted.HasTimeTrajectory()) {
    return predicted.SamplesAsTrajectory();
  }
  if (predicted.HasPathGeometry()) {
    return predicted.PathPointsAsTrajectory();
  }
  return {};
}

double PathEndS(const std::vector<WorldModelTrajectoryPoint>& path) {
  if (path.size() < 2U || !std::isfinite(path.back().s) ||
      !std::isfinite(path.front().s)) {
    return 0.0;
  }
  return std::max(0.0, path.back().s);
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
  const auto& trailer_config =
      EffectiveTrailerConfig(frame->ego_model(), ego_geometry.trailer);
  EgoRegionMap* regions = &world_model->ego_region_map;

  // --- bodies --------------------------------------------------------------
  VehicleBodyPose tractor;
  tractor.reference = {ego.loc_x, ego.loc_y};
  tractor.heading = ego.loc_heading;
  tractor.front_offset_m = ego_geometry.ego_front_offset_m;
  tractor.rear_offset_m = ego_geometry.ego_rear_offset_m;
  tractor.half_width_m = ego_geometry.ego_half_width_m;
  regions->tractor_polygon = BodyPolygon(tractor);

  VehicleBodyPose trailer;
  double articulation_rad = 0.0;
  regions->has_trailer = ResolveTrailerBody(
      *frame, config, trailer_config, ego, &trailer, &articulation_rad);
  if (regions->has_trailer) {
    regions->trailer_polygon = BodyPolygon(trailer);
    regions->articulation_angle_rad = articulation_rad;
    regions->articulation_angle_valid = true;
  }

  const geom::Point2D bumper =
      OffsetPoint(tractor.reference, tractor.heading, tractor.front_offset_m,
                  0.0);
  const double lane_width = ClampLaneWidth(config.default_lane_width_m, config);
  const double half_w = tractor.half_width_m;
  const double driving_offset =
      std::max(0.0, config.front_driving_lateral_offset_m);
  const double driving_half_width = half_w + driving_offset;
  const double bumper_s = std::max(0.0, tractor.front_offset_m);

  // --- predicted path + driving corridor far-s -----------------------------
  const auto& predicted_trajectory = frame->ego_model().PredictedTrajectory();
  std::vector<WorldModelTrajectoryPoint> driving_path =
      LoadDrivingPath(predicted_trajectory);

  const double unclamped_driving_max_s = PathEndS(driving_path);
  double corridor_end_s = unclamped_driving_max_s;
  if (config.front_driving_clamp_to_lead) {
    double lead_bound_m = 0.0;
    const double driving_query_end_s =
        std::max(unclamped_driving_max_s, bumper_s);
    if (LeadRearDistanceAlongTrajectory(
            *frame, ego, driving_path, bumper_s,
            config.front_driving_lead_bound_margin_m, driving_query_end_s,
            &lead_bound_m)) {
      corridor_end_s =
          std::min(corridor_end_s, bumper_s + std::max(0.0, lead_bound_m));
    }
  }

  // --- front driving / blind -----------------------------------------------
  // Driving: unbuffered tractor occupancy, half = ego_half + lateral_offset.
  // Blind: same path/far basis when moving; travel = min(blind_len, corridor).
  // Stationary / no path → full blind length along heading.
  regions->front_driving_area = BuildOccupancyWithHeadingFallback(
      driving_path, tractor, driving_half_width, corridor_end_s,
      /*try_path=*/driving_path.size() >= 1U);

  {
    double blind_travel = std::max(0.0, config.front_blind_length_m);
    const bool moving_with_path =
        std::isfinite(ego.speed_mps) && ego.speed_mps > 0.2 &&
        unclamped_driving_max_s > kEpsilon && driving_path.size() >= 1U;
    if (moving_with_path) {
      blind_travel = std::min(blind_travel, corridor_end_s);
    }
    regions->front_blind_area = BuildOccupancyWithHeadingFallback(
        driving_path, tractor, half_w, blind_travel,
        /*try_path=*/moving_with_path && blind_travel > kEpsilon);
  }

  // --- rear box ------------------------------------------------------------
  // Straight back from the tail along body heading. Not paved on history.
  // Trailer present → trailer tail/heading. Reverse suppresses the ROI.
  const double rear_half_width = 0.5 * config.rear_lane_count * lane_width;
  const double rear_length = std::max(
      0.0, injector_->internal()->config().world_model.history_retain_length_m);
  if (!IsEgoReversing(frame->ego_model())) {
    const VehicleBodyPose& tail = regions->has_trailer ? trailer : tractor;
    regions->ego_rear_area =
        BuildRearBox(BodyRearBumper(tail), tail.heading, rear_half_width,
                     rear_length);
  }

  // --- side + high-risk body strips ----------------------------------------
  const double side_outer =
      half_w + config.side_adjacent_lane_count * lane_width;
  const double high_risk_outer = half_w + config.high_risk_lateral_m;
  const double side_lon_extend = config.side_longitudinal_extend_m;
  const double high_risk_rear = config.high_risk_rear_extend_m;

  BuildBodySideStrips(tractor, trailer, regions->has_trailer, true,
                      side_lon_extend, 0.0, side_lon_extend, 0.0, side_outer,
                      half_w, &regions->ego_left_area);
  BuildBodySideStrips(tractor, trailer, regions->has_trailer, false,
                      side_lon_extend, 0.0, side_lon_extend, 0.0, side_outer,
                      half_w, &regions->ego_right_area);
  BuildBodySideStrips(tractor, trailer, regions->has_trailer, true, 0.0,
                      high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
                      half_w, &regions->ego_left_high_risk_area);
  BuildBodySideStrips(tractor, trailer, regions->has_trailer, false, 0.0,
                      high_risk_rear, 0.0, high_risk_rear, high_risk_outer,
                      half_w, &regions->ego_right_high_risk_area);

  // --- forward ribbons: high-risk hat + crossing ---------------------------
  // Bumper-corner ribbons on driving_path from axle s=0, hugging driving
  // outer. Travel = corridor_end_s (hat also capped by high_risk_front).
  // Outer laterals subtract front_driving_lateral_offset already in driving.
  const double crossing_travel = std::max(0.0, corridor_end_s);
  const double crossing_inner = driving_half_width;
  const double crossing_outer = ContourAwareOuterLateral(
      driving_half_width, config.crossing_lane_count * lane_width,
      driving_offset);

  const double high_risk_hat_travel = std::min(
      std::max(0.0, config.high_risk_front_extend_m), crossing_travel);
  const double hat_inner = driving_half_width;
  const double hat_outer = ContourAwareOuterLateral(
      driving_half_width, std::max(0.0, config.high_risk_lateral_m),
      driving_offset);

  std::vector<WorldModelTrajectoryPoint> ribbon_path = driving_path;
  if (ribbon_path.empty() && predicted_trajectory.HasPathGeometry()) {
    ribbon_path = predicted_trajectory.PathPointsAsTrajectory();
  }
  ExtendSliceToS(&ribbon_path,
                 std::max(crossing_travel, high_risk_hat_travel));

  const auto append_ribbon = [&](double travel, double inner_lat,
                                 double outer_lat, bool left,
                                 std::vector<geom::Polygon2D>* out) {
    AppendBumperCornerRibbon(ribbon_path, bumper, tractor.heading,
                             tractor.front_offset_m, travel, inner_lat,
                             outer_lat, left, out);
  };

  append_ribbon(high_risk_hat_travel, hat_inner, hat_outer, true,
                &regions->ego_left_high_risk_area);
  append_ribbon(high_risk_hat_travel, hat_inner, hat_outer, false,
                &regions->ego_right_high_risk_area);

  if (crossing_travel > kEpsilon) {
    regions->left_crossing_area.clear();
    regions->right_crossing_area.clear();
    append_ribbon(crossing_travel, crossing_inner, crossing_outer, true,
                  &regions->left_crossing_area);
    append_ribbon(crossing_travel, crossing_inner, crossing_outer, false,
                  &regions->right_crossing_area);
  }

  regions->valid = regions->HasBody();
  world_model->has_ego_region_map = regions->valid;
  if (!regions->valid) {
    regions->invalid_reason = "empty_body";
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
