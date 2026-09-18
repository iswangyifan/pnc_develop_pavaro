/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/lane_topology_calculator.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kSampleStepM = 1.0;
constexpr double kMinOverlapDistanceM = 1.0;
constexpr double kMaxOverlapDistanceM = 2.0;
constexpr double kOverlapHeadingRad = 30.0 * M_PI / 180.0;
constexpr double kNearCoincidentDistanceM = 0.5;
constexpr double kNearCoincidentHeadingRad = 15.0 * M_PI / 180.0;
constexpr double kNearCoincidentCoverage = 0.8;
constexpr double kMinCrossingAngleRad = 20.0 * M_PI / 180.0;
constexpr double kCrossingSideSampleM = 2.0;
constexpr double kMinCrossingSideSeparationM = 0.25;
constexpr double kTopologyEndToleranceM = 2.0;
// A single lane centerline must be continuous. Perception can concatenate
// disconnected branches into pts_center; accepting such a jump makes the
// later x-sort create hundreds-of-meters zig-zags and corrupt accumulated s.
constexpr double kMaxPointJumpM = 20.0;
constexpr double kEpsilon = 1.0e-6;

struct LanePolyline {
  int32_t id = 0;
  std::vector<geometry::Point2D> points;
  std::vector<double> accumulated_s;

  double length() const {
    return accumulated_s.empty() ? 0.0 : accumulated_s.back();
  }
};

struct PointAtX {
  geometry::Point2D point;
  double s = 0.0;
  double heading = 0.0;
};

using PointVector = std::vector<geometry::Point2D>;

bool NormalizeMonotonicComponent(PointVector* component) {
  if (component == nullptr || component->size() < 2U) {
    return false;
  }

  PointVector unique_points;
  unique_points.reserve(component->size());
  for (const auto& point : *component) {
    if (unique_points.empty() ||
        geometry::Distance(unique_points.back(), point) > kEpsilon) {
      unique_points.emplace_back(point);
    }
  }
  if (unique_points.size() < 2U) {
    return false;
  }

  bool increasing = false;
  bool decreasing = false;
  for (std::size_t i = 1; i < unique_points.size(); ++i) {
    const double dx = unique_points[i].x - unique_points[i - 1U].x;
    increasing = increasing || dx > kEpsilon;
    decreasing = decreasing || dx < -kEpsilon;
  }
  if (increasing && decreasing) {
    return false;
  }
  if (decreasing) {
    std::reverse(unique_points.begin(), unique_points.end());
  }
  *component = std::move(unique_points);
  return true;
}

double PolylineLength(const PointVector& points) {
  double length = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    length += geometry::Distance(points[i - 1U], points[i]);
  }
  return length;
}

bool BuildLanePolyline(const pnc::LaneInfo& lane_info,
                       LanePolyline* polyline) {
  if (polyline == nullptr) {
    return false;
  }

  polyline->id = lane_info.lane_id();
  polyline->points.clear();
  polyline->accumulated_s.clear();

  for (const auto& point : lane_info.pts_center()) {
    geometry::Point2D p{point.x(), point.y()};
    if (!geometry::IsFinitePoint(p)) {
      continue;
    }
    if (!polyline->points.empty() &&
        geometry::Distance(polyline->points.back(), p) <= kEpsilon) {
      continue;
    }
    polyline->points.emplace_back(p);
  }

  // Some EM-lane producers publish only the cubic representation.
  if (polyline->points.size() < 2U && lane_info.has_curve_center()) {
    const auto& curve = lane_info.curve_center();
    const double start = curve.start();
    const double end = curve.end();
    if (geometry::IsFinite(start) && geometry::IsFinite(end) &&
        end > start) {
      polyline->points.clear();
      const std::size_t sample_count = static_cast<std::size_t>(
          std::ceil((end - start) / kSampleStepM)) + 1U;
      polyline->points.reserve(sample_count);
      for (std::size_t i = 0; i < sample_count; ++i) {
        const double x = std::min(
            end, start + static_cast<double>(i) * kSampleStepM);
        const double y = curve.c0() + curve.c1() * x +
                         curve.c2() * x * x + curve.c3() * x * x * x;
        geometry::Point2D p{x, y};
        if (geometry::IsFinitePoint(p)) {
          polyline->points.emplace_back(p);
        }
      }
    }
  }

  if (polyline->points.size() < 2U) {
    return false;
  }

  // Split disconnected branches first. Only a continuous component that is
  // monotonic in the EM longitudinal x coordinate can be safely used by the
  // x-based topology scan below. Select the longest valid component so a
  // malformed appended branch cannot inflate lane_length or accumulated_s.
  std::vector<PointVector> components;
  PointVector component;
  component.reserve(polyline->points.size());
  for (const auto& point : polyline->points) {
    if (!component.empty() &&
        geometry::Distance(component.back(), point) > kMaxPointJumpM) {
      components.emplace_back(std::move(component));
      component.clear();
    }
    component.emplace_back(point);
  }
  if (!component.empty()) {
    components.emplace_back(std::move(component));
  }

  PointVector best_component;
  double best_length = 0.0;
  for (auto& candidate : components) {
    if (!NormalizeMonotonicComponent(&candidate)) {
      continue;
    }
    const double candidate_length = PolylineLength(candidate);
    if (candidate_length > best_length) {
      best_length = candidate_length;
      best_component = std::move(candidate);
    }
  }
  polyline->points = std::move(best_component);
  if (polyline->points.size() < 2U) {
    return false;
  }

  polyline->accumulated_s.assign(polyline->points.size(), 0.0);
  for (std::size_t i = 1; i < polyline->points.size(); ++i) {
    polyline->accumulated_s[i] =
        polyline->accumulated_s[i - 1] +
        geometry::Distance(polyline->points[i - 1], polyline->points[i]);
  }
  return polyline->length() > kEpsilon;
}

bool InterpolateAtX(const LanePolyline& lane, double x, PointAtX* result) {
  if (result == nullptr || lane.points.size() < 2U ||
      x < lane.points.front().x - kEpsilon ||
      x > lane.points.back().x + kEpsilon) {
    return false;
  }

  auto upper = std::upper_bound(
      lane.points.begin(), lane.points.end(), x,
      [](double value, const geometry::Point2D& point) {
        return value < point.x;
      });
  std::size_t index =
      upper == lane.points.begin()
          ? 0U
          : static_cast<std::size_t>(upper - lane.points.begin() - 1);
  if (index + 1U >= lane.points.size()) {
    index = lane.points.size() - 2U;
  }

  const auto& start = lane.points[index];
  const auto& end = lane.points[index + 1U];
  const double dx = end.x - start.x;
  const double ratio = std::fabs(dx) <= kEpsilon
                           ? 0.0
                           : geometry::Clamp((x - start.x) / dx, 0.0, 1.0);
  result->point.x = start.x + ratio * (end.x - start.x);
  result->point.y = start.y + ratio * (end.y - start.y);
  result->s = lane.accumulated_s[index] +
              ratio * (lane.accumulated_s[index + 1U] -
                       lane.accumulated_s[index]);
  result->heading = std::atan2(end.y - start.y, end.x - start.x);
  return geometry::IsFinitePoint(result->point) && geometry::IsFinite(result->s) &&
         geometry::IsFinite(result->heading);
}

double CrossProduct(const geometry::Point2D& lhs,
                    const geometry::Point2D& rhs) {
  return lhs.x * rhs.y - lhs.y * rhs.x;
}

double AcuteAngleDifference(double lhs_heading, double rhs_heading) {
  const double normalized = std::fabs(geometry::NormalizeAngle(
      lhs_heading - rhs_heading));
  return std::min(normalized, M_PI - normalized);
}

bool AreNearlyCoincident(const LanePolyline& lhs, const LanePolyline& rhs,
                         double x_start, double x_end) {
  if (x_end < x_start - kEpsilon) {
    return false;
  }

  const double x_range = std::max(0.0, x_end - x_start);
  const std::size_t sample_count = std::max<std::size_t>(
      2U, static_cast<std::size_t>(std::ceil(x_range / kSampleStepM)) + 1U);
  std::size_t valid_sample_count = 0U;
  std::size_t coincident_sample_count = 0U;
  for (std::size_t i = 0; i < sample_count; ++i) {
    const double ratio = sample_count <= 1U
                             ? 0.0
                             : static_cast<double>(i) /
                                   static_cast<double>(sample_count - 1U);
    const double x = x_start + ratio * x_range;
    PointAtX lhs_at_x;
    PointAtX rhs_at_x;
    if (!InterpolateAtX(lhs, x, &lhs_at_x) ||
        !InterpolateAtX(rhs, x, &rhs_at_x)) {
      continue;
    }
    ++valid_sample_count;
    const double distance =
        geometry::Distance(lhs_at_x.point, rhs_at_x.point);
    const double heading_error = AcuteAngleDifference(lhs_at_x.heading,
                                                      rhs_at_x.heading);
    if (distance <= kNearCoincidentDistanceM &&
        heading_error <= kNearCoincidentHeadingRad) {
      ++coincident_sample_count;
    }
  }

  if (valid_sample_count < 2U) {
    return false;
  }
  const std::size_t required_sample_count = static_cast<std::size_t>(
      std::ceil(kNearCoincidentCoverage * valid_sample_count));
  return coincident_sample_count >= required_sample_count;
}

double SignedLateralSeparation(const PointAtX& lhs, const PointAtX& rhs) {
  const geometry::Point2D tangent{std::cos(lhs.heading),
                                  std::sin(lhs.heading)};
  const geometry::Point2D relative{rhs.point.x - lhs.point.x,
                                    rhs.point.y - lhs.point.y};
  return CrossProduct(tangent, relative);
}

bool HasCrossingSeparation(const LanePolyline& lhs, const LanePolyline& rhs,
                           const geometry::Point2D& intersection) {
  const double before_x = intersection.x - kCrossingSideSampleM;
  const double after_x = intersection.x + kCrossingSideSampleM;
  PointAtX lhs_before;
  PointAtX rhs_before;
  PointAtX lhs_after;
  PointAtX rhs_after;
  if (!InterpolateAtX(lhs, before_x, &lhs_before) ||
      !InterpolateAtX(rhs, before_x, &rhs_before) ||
      !InterpolateAtX(lhs, after_x, &lhs_after) ||
      !InterpolateAtX(rhs, after_x, &rhs_after)) {
    return false;
  }

  const double before_distance =
      geometry::Distance(lhs_before.point, rhs_before.point);
  const double after_distance =
      geometry::Distance(lhs_after.point, rhs_after.point);
  if (before_distance < kMinCrossingSideSeparationM ||
      after_distance < kMinCrossingSideSeparationM) {
    return false;
  }

  const double before_signed =
      SignedLateralSeparation(lhs_before, rhs_before);
  const double after_signed = SignedLateralSeparation(lhs_after, rhs_after);
  return std::fabs(before_signed) >= kMinCrossingSideSeparationM &&
         std::fabs(after_signed) >= kMinCrossingSideSeparationM &&
         before_signed * after_signed < -kEpsilon;
}

struct SegmentIntersection {
  double lhs_s = 0.0;
  double rhs_s = 0.0;
  geometry::Point2D point;
};

bool FindSegmentIntersection(const LanePolyline& lhs, const LanePolyline& rhs,
                             SegmentIntersection* intersection) {
  if (intersection == nullptr) {
    return false;
  }
  for (std::size_t i = 1; i < lhs.points.size(); ++i) {
    const auto& p = lhs.points[i - 1];
    const auto& p_next = lhs.points[i];
    const geometry::Point2D r{p_next.x - p.x, p_next.y - p.y};
    for (std::size_t j = 1; j < rhs.points.size(); ++j) {
      const auto& q = rhs.points[j - 1];
      const auto& q_next = rhs.points[j];
      const geometry::Point2D s{q_next.x - q.x, q_next.y - q.y};
      const double denominator = CrossProduct(r, s);
      if (std::fabs(denominator) <= kEpsilon) {
        continue;
      }
      const geometry::Point2D q_minus_p{q.x - p.x, q.y - p.y};
      const double t = CrossProduct(q_minus_p, s) / denominator;
      const double u = CrossProduct(q_minus_p, r) / denominator;
      if (t < -kEpsilon || t > 1.0 + kEpsilon || u < -kEpsilon ||
          u > 1.0 + kEpsilon) {
        continue;
      }

      const double lhs_heading = std::atan2(r.y, r.x);
      const double rhs_heading = std::atan2(s.y, s.x);
      if (AcuteAngleDifference(lhs_heading, rhs_heading) <
          kMinCrossingAngleRad) {
        continue;
      }

      const double lhs_ratio = geometry::Clamp(t, 0.0, 1.0);
      const double rhs_ratio = geometry::Clamp(u, 0.0, 1.0);
      const geometry::Point2D intersection_point{
          p.x + lhs_ratio * r.x, p.y + lhs_ratio * r.y};
      if (!HasCrossingSeparation(lhs, rhs, intersection_point)) {
        continue;
      }

      intersection->lhs_s = lhs.accumulated_s[i - 1] +
                            lhs_ratio * (lhs.accumulated_s[i] -
                                         lhs.accumulated_s[i - 1]);
      intersection->rhs_s = rhs.accumulated_s[j - 1] +
                            rhs_ratio * (rhs.accumulated_s[j] -
                                         rhs.accumulated_s[j - 1]);
      intersection->point = intersection_point;
      return geometry::IsFinite(intersection->lhs_s) &&
             geometry::IsFinite(intersection->rhs_s) &&
             geometry::IsFinitePoint(intersection->point);
    }
  }
  return false;
}

void SetTopologyFlags(WorldModelLaneTopology* topology,
                      bool is_crossing) {
  if (topology == nullptr) {
    return;
  }
  topology->lane_overlap = !is_crossing;
  topology->lane_split = topology->lane_overlap &&
                         topology->start_s <= kTopologyEndToleranceM &&
                         topology->end_s <
                             topology->lane_length - kTopologyEndToleranceM;
  topology->lane_merge = topology->lane_overlap &&
                         topology->start_s > kTopologyEndToleranceM &&
                         topology->end_s >=
                             topology->lane_length - kTopologyEndToleranceM;
  topology->lane_cross = is_crossing;
}

void AppendTopology(const LanePolyline& lane, int32_t overlap_lane_id,
                    double start_s, double end_s, bool is_crossing,
                    std::vector<WorldModelLaneTopology>* infos) {
  if (infos == nullptr || lane.length() <= kEpsilon) {
    return;
  }
  WorldModelLaneTopology topology;
  topology.lane_id = lane.id;
  topology.overlap_lane_id = overlap_lane_id;
  topology.start_s = geometry::Clamp(std::min(start_s, end_s), 0.0,
                                     lane.length());
  topology.end_s = geometry::Clamp(std::max(start_s, end_s), 0.0,
                                   lane.length());
  topology.lane_length = lane.length();
  topology.valid = true;
  topology.type = LaneTopologyType::kOverlap;
  SetTopologyFlags(&topology, is_crossing);
  infos->emplace_back(topology);
}

}  // namespace

bool LaneTopologyCalculator::Calculate(
    const pnc::EmLanes& em_lanes,
    std::vector<WorldModelLaneTopology>* infos) const {
  if (infos == nullptr) {
    return false;
  }
  infos->clear();

  std::vector<LanePolyline> lanes;
  lanes.reserve(em_lanes.lane_info_size());
  for (const auto& lane_info : em_lanes.lane_info()) {
    LanePolyline lane;
    if (BuildLanePolyline(lane_info, &lane)) {
      lanes.emplace_back(std::move(lane));
    }
  }

  for (std::size_t i = 0; i < lanes.size(); ++i) {
    for (std::size_t j = i + 1; j < lanes.size(); ++j) {
      const auto& lhs = lanes[i];
      const auto& rhs = lanes[j];
      const double x_start =
          std::max(lhs.points.front().x, rhs.points.front().x);
      const double x_end = std::min(lhs.points.back().x, rhs.points.back().x);
      if (x_end < x_start - kEpsilon) {
        continue;
      }

      // Near-coincident center lines can contain different local segments
      // that meet at a shared bend point.  Do not run all-pairs segment
      // intersection on those lines; let the overlap scan below handle them.
      const bool near_coincident =
          AreNearlyCoincident(lhs, rhs, x_start, x_end);
      SegmentIntersection intersection;
      const bool crossing =
          !near_coincident && FindSegmentIntersection(lhs, rhs, &intersection);
      if (crossing) {
        AppendTopology(lhs, rhs.id, intersection.lhs_s, intersection.lhs_s,
                       true, infos);
        AppendTopology(rhs, lhs.id, intersection.rhs_s, intersection.rhs_s,
                       true, infos);
        continue;
      }

      bool in_overlap = false;
      double lhs_start_s = 0.0;
      double lhs_end_s = 0.0;
      double rhs_start_s = 0.0;
      double rhs_end_s = 0.0;
      for (double x = x_start; x <= x_end + kEpsilon;
           x += kSampleStepM) {
        const double sample_x = std::min(x, x_end);
        PointAtX lhs_at_x;
        PointAtX rhs_at_x;
        if (!InterpolateAtX(lhs, sample_x, &lhs_at_x) ||
            !InterpolateAtX(rhs, sample_x, &rhs_at_x)) {
          continue;
        }
        const double distance = geometry::Distance(lhs_at_x.point,
                                                   rhs_at_x.point);
        const double heading_error = std::fabs(geometry::NormalizeAngle(
            lhs_at_x.heading - rhs_at_x.heading));
        if (!in_overlap) {
          if (distance <= kMinOverlapDistanceM &&
              heading_error <= kOverlapHeadingRad) {
            in_overlap = true;
            lhs_start_s = lhs_at_x.s;
            rhs_start_s = rhs_at_x.s;
          }
          continue;
        }

        if (distance > kMaxOverlapDistanceM) {
          break;
        }
        lhs_end_s = lhs_at_x.s;
        rhs_end_s = rhs_at_x.s;
      }

      if (in_overlap) {
        if (lhs_end_s < lhs_start_s) {
          lhs_end_s = lhs_start_s;
        }
        if (rhs_end_s < rhs_start_s) {
          rhs_end_s = rhs_start_s;
        }
        AppendTopology(lhs, rhs.id, lhs_start_s, lhs_end_s, false, infos);
        AppendTopology(rhs, lhs.id, rhs_start_s, rhs_end_s, false, infos);
      }
    }
  }

  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
