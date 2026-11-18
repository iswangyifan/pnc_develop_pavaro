/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_free_l_space.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/geometry/collision_buffer.h"
#include "common/geometry/geometry2d.h"
#include "common/world/prediction_obstacle_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kRearWindowM = 5.0;
constexpr double kDefaultFrontWindowMinM = 5.0;
constexpr double kFrontWindowTimeSec = 0.5;
constexpr double kStaticFrontWindowTimeSec = 3.0;
// Fallback when the configured dynamic horizon is not positive/finite.
constexpr double kDefaultHorizonSec = 2.5;
constexpr double kPostCollisionProjectionSec = 0.5;
constexpr double kSampleDtSec = 0.2;
constexpr double kBoundarySampleStepM = 2.0;
// OCC guardrail outline needs major/minor spread >= this to define a rail axis.
constexpr double kOccGuardrailMinAxisRatio = 3.0;
constexpr double kRefSampleStepM = 2.0;
constexpr double kDefaultLateralDomainM = 12.0;
// Unknown road extent must not inherit the full configured lateral domain.
constexpr double kDefaultNoBoundarySideDomainM = 4.0;
constexpr double kMinIntervalM = 1.0e-3;
constexpr int kMaxBoundarySamplesPerLine = 400;
// Local segment window for projection (ref is ~2 m spaced).
constexpr std::size_t kProjectNeighborSegments = 3;
constexpr double kBoundaryXPadM = 4.0;
constexpr uint32_t kPrimaryDebugObstacle = 1;
// Match the existing leader-boundary untrust clearance, without borrowing its
// nearest-endpoint fallback or its per-side longitudinal suppression window.
constexpr double kLeaderBoundaryMinBeyondM = 0.5;
constexpr double kMaxBoundaryLeaderRangeM = 150.0;

struct RefVertex {
  double x = 0.0;
  double y = 0.0;
  double s = 0.0;
};

struct SamplePose {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
};

enum class BoundarySide { UNKNOWN, LEFT, RIGHT };

struct BoundarySample {
  geom::Point2D point;
  geom::Point2D tangent;
  BoundarySide side = BoundarySide::UNKNOWN;
  bool is_virtual = false;
};

bool IsRoadBoundaryLine(const WorldModelLaneLine& line) {
  if (line.source.find("road_boundary") != std::string::npos) {
    return true;
  }
  return line.type.find("ROAD_BOUNDARY") != std::string::npos ||
         line.type.find("CURB") != std::string::npos ||
         line.type.find("GUARDRAIL") != std::string::npos;
}

bool IsVirtualBoundaryPoint(const WorldModelLanePoint& point) {
  // Matches pnc::ROAD_BOUNDARY_TYPE_VIRTUAL.
  return point.has_boundary_type && point.boundary_type == 4;
}

bool KeepBoundaryPoint(const WorldModelLanePoint& point, bool line_is_boundary,
                       bool virtual_boundary) {
  if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
    return false;
  }
  if (virtual_boundary) {
    return IsVirtualBoundaryPoint(point);
  }
  if (point.has_boundary_type) {
    return IsHardRoadBoundaryPoint(point);
  }
  return line_is_boundary;
}

std::vector<RefVertex> BuildReferenceFromPolyline(
    const WorldModelLaneLine& line) {
  std::vector<RefVertex> reference;
  reference.reserve((line.points.size() / 4) + 2);
  for (std::size_t index = 0; index < line.points.size(); ++index) {
    const auto& point = line.points[index];
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    if (reference.empty()) {
      RefVertex vertex;
      vertex.x = point.x;
      vertex.y = point.y;
      vertex.s = 0.0;
      reference.push_back(vertex);
      continue;
    }
    const double ds =
        std::hypot(point.x - reference.back().x, point.y - reference.back().y);
    if (ds < kMinIntervalM) {
      continue;
    }
    const bool is_last = index + 1 == line.points.size();
    if (!is_last && ds < kRefSampleStepM) {
      continue;
    }
    RefVertex vertex;
    vertex.x = point.x;
    vertex.y = point.y;
    vertex.s = reference.back().s + ds;
    reference.push_back(vertex);
  }
  return reference;
}

bool ProjectOntoSegment(const RefVertex& a, const RefVertex& b, double x,
                        double y, double* distance_sq, double* s, double* l) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length_sq = dx * dx + dy * dy;
  if (length_sq < kMinIntervalM * kMinIntervalM) {
    return false;
  }
  double ratio = ((x - a.x) * dx + (y - a.y) * dy) / length_sq;
  ratio = std::max(0.0, std::min(1.0, ratio));
  const double px = a.x + ratio * dx;
  const double py = a.y + ratio * dy;
  const double offset_x = x - px;
  const double offset_y = y - py;
  *distance_sq = offset_x * offset_x + offset_y * offset_y;
  const double length = std::sqrt(length_sq);
  *s = a.s + ratio * length;
  *l = (dx * offset_y - dy * offset_x) / length;
  return std::isfinite(*s) && std::isfinite(*l);
}

bool ProjectToReference(const std::vector<RefVertex>& reference, double x,
                        double y, double* s, double* l,
                        geom::Point2D* normal = nullptr) {
  if (s == nullptr || l == nullptr || reference.size() < 2) {
    return false;
  }
  // Seed near the point using monotonic-ish vehicle-frame x, then only scan a
  // few neighboring segments (O(1) instead of O(n) on dense lead refs).
  auto it = std::lower_bound(
      reference.begin(), reference.end(), x,
      [](const RefVertex& vertex, double value) { return vertex.x < value; });
  std::size_t seed = 1;
  if (it == reference.begin()) {
    seed = 1;
  } else if (it == reference.end()) {
    seed = reference.size() - 1;
  } else {
    seed = static_cast<std::size_t>(it - reference.begin());
  }
  const std::size_t begin_i =
      seed > kProjectNeighborSegments ? seed - kProjectNeighborSegments : 1;
  const std::size_t end_i =
      std::min(reference.size(), seed + kProjectNeighborSegments + 1);

  double best_distance_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  for (std::size_t i = begin_i; i < end_i; ++i) {
    double distance_sq = 0.0;
    double candidate_s = 0.0;
    double candidate_l = 0.0;
    if (!ProjectOntoSegment(reference[i - 1], reference[i], x, y, &distance_sq,
                            &candidate_s, &candidate_l)) {
      continue;
    }
    if (distance_sq < best_distance_sq) {
      best_distance_sq = distance_sq;
      *s = candidate_s;
      *l = candidate_l;
      if (normal != nullptr) {
        const auto& a = reference[i - 1];
        const auto& b = reference[i];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        *normal = {-(b.y - a.y) / length, (b.x - a.x) / length};
      }
      found = true;
    }
  }
  return found;
}

std::vector<geom::Point2D> BuildPassedLeadPath(
    const std::vector<RefVertex>& reference,
    const geom::Point2D* leader_position) {
  std::vector<geom::Point2D> path;
  if (leader_position == nullptr || !geom::IsFinitePoint(*leader_position) ||
      leader_position->x <= 0.0 ||
      geom::Distance({}, *leader_position) > kMaxBoundaryLeaderRangeM) {
    return path;
  }
  double leader_s = 0.0;
  double leader_l = 0.0;
  if (!ProjectToReference(reference, leader_position->x, leader_position->y,
                          &leader_s, &leader_l)) {
    return path;
  }
  path.reserve(reference.size() + 1);
  for (const auto& vertex : reference) {
    if (vertex.s >= leader_s) {
      break;
    }
    path.push_back({vertex.x, vertex.y});
  }
  // End at the measured leader, not at future LEAD-reference points.
  path.push_back(*leader_position);
  return path;
}

bool LeaderCrossedVirtualBoundary(
    const WorldModelLaneLine& line,
    const std::vector<geom::Point2D>& passed_lead_path) {
  const double side = line.type == "LEFT_ROAD_BOUNDARY" ? 1.0 :
                      line.type == "RIGHT_ROAD_BOUNDARY" ? -1.0 : 0.0;
  if (side == 0.0 || passed_lead_path.size() < 2) {
    return false;
  }
  const auto& leader = passed_lead_path.back();
  // Use the actual finite virtual segments, never a line across hard/NONE gaps.
  double nearest_distance = std::numeric_limits<double>::infinity();
  double nearest_signed_distance = 0.0;
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& a = line.points[i - 1];
    const auto& b = line.points[i];
    if (!IsVirtualBoundaryPoint(a) || !IsVirtualBoundaryPoint(b) ||
        !std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(b.x) || !std::isfinite(b.y)) {
      continue;
    }
    const geom::Point2D start{a.x, a.y};
    const geom::Point2D end{b.x, b.y};
    const double length = geom::Distance(start, end);
    if (length < kMinIntervalM) {
      continue;
    }
    const double distance = geom::DistancePointToSegment(leader, start, end);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      nearest_signed_distance = geom::Cross(start, end, leader) / length;
    }
  }
  if (!std::isfinite(nearest_distance)) {
    return false;
  }
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& a = line.points[i - 1];
    const auto& b = line.points[i];
    if (!IsVirtualBoundaryPoint(a) || !IsVirtualBoundaryPoint(b) ||
        !std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(b.x) || !std::isfinite(b.y)) {
      continue;
    }
    const geom::Point2D start{a.x, a.y};
    const geom::Point2D end{b.x, b.y};
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    if (geom::Distance(start, end) < kMinIntervalM) {
      continue;
    }
    for (std::size_t j = 1; j < passed_lead_path.size(); ++j) {
      const auto& before = passed_lead_path[j - 1];
      const auto& after = passed_lead_path[j];
      if (!geom::SegmentsIntersect(start, end, before, after)) {
        continue;
      }
      // Orient the boundary along LEAD travel; reversing input point order
      // must not exchange the road's inside and outside.
      const double alignment =
          dx * (after.x - before.x) + dy * (after.y - before.y);
      if (std::fabs(alignment) <= geom::kEpsilon) {
        continue;
      }
      const double orientation = alignment > 0.0 ? 1.0 : -1.0;
      const double outward_motion = side * orientation *
          (dx * (after.y - before.y) - dy * (after.x - before.x));
      if (outward_motion > geom::kEpsilon &&
          side * orientation * nearest_signed_distance >
              kLeaderBoundaryMinBeyondM) {
        return true;
      }
    }
  }
  return false;
}

void AddOccupied(double l_min, double l_max, double lateral_domain_m,
                 std::vector<LateralLInterval>* occupied) {
  if (occupied == nullptr || !std::isfinite(l_min) || !std::isfinite(l_max)) {
    return;
  }
  if (l_max < l_min) {
    std::swap(l_min, l_max);
  }
  l_min = std::max(l_min, -lateral_domain_m);
  l_max = std::min(l_max, lateral_domain_m);
  if (l_max - l_min < kMinIntervalM) {
    return;
  }
  occupied->push_back(LateralLInterval{l_min, l_max});
}

bool IsRearVehicle(const WorldModelObstacle& obstacle, double ego_rear_x_m) {
  if (obstacle.type != WorldModelObstacle::ObstacleType::VEHICLE) {
    return false;
  }
  // Classify using the current, uninflated body and the active rear bumper.
  // A vehicle already alongside/overlapping ego keeps its full occupancy.
  const double half_extent_x =
      0.5 * (std::max(0.0, obstacle.length) *
                 std::fabs(std::cos(obstacle.heading)) +
             std::max(0.0, obstacle.width) *
                 std::fabs(std::sin(obstacle.heading)));
  const double front_x = obstacle.x + half_extent_x;
  return std::isfinite(front_x) && front_x < ego_rear_x_m;
}

void AddObstacleOccupied(double l_min, double l_max, double lateral_domain_m,
                         const LateralLInterval* protected_l,
                         std::vector<LateralLInterval>* occupied) {
  if (protected_l == nullptr || l_max < protected_l->l_min ||
      l_min > protected_l->l_max) {
    AddOccupied(l_min, l_max, lateral_domain_m, occupied);
    return;
  }
  // Trim this rear vehicle's contribution before merging. Other obstacles
  // and road boundaries can still occupy every part of the protected strip.
  if (l_min < protected_l->l_min) {
    AddOccupied(l_min, protected_l->l_min, lateral_domain_m, occupied);
  }
  if (l_max > protected_l->l_max) {
    AddOccupied(protected_l->l_max, l_max, lateral_domain_m, occupied);
  }
}

std::vector<LateralLInterval> MergeOccupied(
    std::vector<LateralLInterval> occupied) {
  if (occupied.empty()) {
    return occupied;
  }
  std::sort(occupied.begin(), occupied.end(),
            [](const LateralLInterval& lhs, const LateralLInterval& rhs) {
              return lhs.l_min < rhs.l_min;
            });
  std::vector<LateralLInterval> merged;
  merged.push_back(occupied.front());
  for (std::size_t i = 1; i < occupied.size(); ++i) {
    if (occupied[i].l_min <= merged.back().l_max + kMinIntervalM) {
      merged.back().l_max = std::max(merged.back().l_max, occupied[i].l_max);
    } else {
      merged.push_back(occupied[i]);
    }
  }
  return merged;
}

std::vector<LateralLInterval> ComplementPassable(
    const std::vector<LateralLInterval>& occupied, double domain_min,
    double domain_max) {
  std::vector<LateralLInterval> passable;
  double cursor = domain_min;
  for (const auto& interval : occupied) {
    if (interval.l_max <= cursor) {
      continue;
    }
    if (interval.l_min >= domain_max) {
      break;
    }
    if (interval.l_min > cursor + kMinIntervalM) {
      passable.push_back(LateralLInterval{cursor, interval.l_min});
    }
    cursor = std::max(cursor, interval.l_max);
    if (cursor >= domain_max) {
      break;
    }
  }
  if (cursor < domain_max - kMinIntervalM) {
    passable.push_back(LateralLInterval{cursor, domain_max});
  }
  return passable;
}

// Nearest passable gap on each side of l = 0. Used when no gap crosses 0.
std::vector<LateralLInterval> SelectNearestLeftRightPassable(
    const std::vector<LateralLInterval>& passable) {
  const LateralLInterval* left = nullptr;
  const LateralLInterval* right = nullptr;
  for (const auto& interval : passable) {
    if (interval.l_min >= 0.0) {
      if (left == nullptr || interval.l_min < left->l_min) {
        left = &interval;
      }
    } else if (interval.l_max <= 0.0) {
      if (right == nullptr || interval.l_max > right->l_max) {
        right = &interval;
      }
    }
  }
  std::vector<LateralLInterval> selected;
  if (right != nullptr) {
    selected.push_back(*right);
  }
  if (left != nullptr) {
    selected.push_back(*left);
  }
  return selected;
}

const LateralLInterval* FindPassableCrossingZero(
    const std::vector<LateralLInterval>& passable) {
  for (const auto& interval : passable) {
    if (interval.l_min < 0.0 && interval.l_max > 0.0) {
      return &interval;
    }
  }
  return nullptr;
}

std::vector<LateralLInterval> SplitIntervalsAtZero(
    const std::vector<LateralLInterval>& intervals) {
  std::vector<LateralLInterval> split;
  split.reserve(intervals.size() + 1);
  for (const auto& interval : intervals) {
    if (interval.l_min < 0.0 && interval.l_max > 0.0) {
      if (0.0 - interval.l_min >= kMinIntervalM) {
        split.push_back(LateralLInterval{interval.l_min, 0.0});
      }
      if (interval.l_max - 0.0 >= kMinIntervalM) {
        split.push_back(LateralLInterval{0.0, interval.l_max});
      }
      continue;
    }
    split.push_back(interval);
  }
  return split;
}

std::vector<LateralLInterval> ShrinkToLatSearchSpace(
    const std::vector<LateralLInterval>& passable, double half_width_m,
    double buffer_m, double min_width_m) {
  std::vector<LateralLInterval> search;
  const double inset = std::max(0.0, half_width_m) + std::max(0.0, buffer_m);
  const double min_width = std::max(kMinIntervalM, min_width_m);
  search.reserve(passable.size());
  for (const auto& interval : passable) {
    const double l_min = interval.l_min + inset;
    const double l_max = interval.l_max - inset;
    if (l_max - l_min < min_width) {
      continue;
    }
    search.push_back(LateralLInterval{l_min, l_max});
  }
  return search;
}

std::vector<LateralLInterval> BuildLatSearchSpace(
    const std::vector<LateralLInterval>& passable, double half_width_m,
    double buffer_m, double min_width_m) {
  const LateralLInterval* spanning = FindPassableCrossingZero(passable);
  if (spanning != nullptr) {
    // Shrink the full crossing gap first so the vehicle center can stay near
    // l = 0, then split into one interval per side.
    return SplitIntervalsAtZero(ShrinkToLatSearchSpace(
        {*spanning}, half_width_m, buffer_m, min_width_m));
  }
  return ShrinkToLatSearchSpace(SelectNearestLeftRightPassable(passable),
                                half_width_m, buffer_m, min_width_m);
}

// Downsample one boundary kind inside the longitudinal free-l window.
// Virtual runs are passed separately so gaps are never joined across hard/NONE.
void AppendDownsampledBoundary(const WorldModelLaneLine& line, double x_min,
                               double x_max, bool virtual_boundary,
                               std::vector<BoundarySample>* samples) {
  if (samples == nullptr || x_max < x_min) {
    return;
  }
  std::vector<geom::Point2D> boundary_points;
  boundary_points.reserve(line.points.size());
  const bool line_is_boundary = IsRoadBoundaryLine(line);
  const BoundarySide side =
      line.type == "LEFT_ROAD_BOUNDARY" ? BoundarySide::LEFT :
      line.type == "RIGHT_ROAD_BOUNDARY" ? BoundarySide::RIGHT :
                                           BoundarySide::UNKNOWN;
  for (const auto& point : line.points) {
    if (!KeepBoundaryPoint(point, line_is_boundary, virtual_boundary)) {
      continue;
    }
    boundary_points.push_back(geom::Point2D{point.x, point.y});
  }
  if (boundary_points.empty()) {
    return;
  }

  const std::size_t first_sample = samples->size();
  geom::Point2D last_emitted{};
  bool has_emitted = false;
  auto emit = [&](const geom::Point2D& point,
                  const geom::Point2D& tangent) {
    if (point.x < x_min || point.x > x_max) {
      return;
    }
    if (has_emitted &&
        geom::Distance(last_emitted, point) + 1.0e-9 < kBoundarySampleStepM) {
      return;
    }
    // Limit this input run, not all previously sampled boundaries: virtual
    // samples must never consume the budget of a later physical road edge.
    if (samples->size() - first_sample >= kMaxBoundarySamplesPerLine) {
      return;
    }
    if (!samples->empty() &&
        samples->back().side == side &&
        samples->back().is_virtual == virtual_boundary &&
        geom::Distance(samples->back().point, point) < kMinIntervalM) {
      return;
    }
    samples->push_back({point, tangent, side, virtual_boundary});
    last_emitted = point;
    has_emitted = true;
  };

  for (std::size_t i = 1; i < boundary_points.size(); ++i) {
    const geom::Point2D& start = boundary_points[i - 1];
    const geom::Point2D& end = boundary_points[i];
    const double seg_x_min = std::min(start.x, end.x);
    const double seg_x_max = std::max(start.x, end.x);
    if (seg_x_max < x_min || seg_x_min > x_max) {
      continue;
    }
    const double segment_m = geom::Distance(start, end);
    if (segment_m < kMinIntervalM) {
      emit(start, {});
      continue;
    }
    const geom::Point2D tangent{(end.x - start.x) / segment_m,
                                (end.y - start.y) / segment_m};
    emit(start, tangent);
    const int steps =
        static_cast<int>(std::floor(segment_m / kBoundarySampleStepM));
    for (int step = 1; step <= steps; ++step) {
      const double ratio =
          (static_cast<double>(step) * kBoundarySampleStepM) / segment_m;
      if (ratio >= 1.0) {
        break;
      }
      emit(geom::Point2D{start.x + ratio * (end.x - start.x),
                         start.y + ratio * (end.y - start.y)}, tangent);
    }
  }
  geom::Point2D last_tangent{};
  if (boundary_points.size() >= 2) {
    const auto& a = boundary_points[boundary_points.size() - 2];
    const auto& b = boundary_points.back();
    const double length = geom::Distance(a, b);
    if (length >= kMinIntervalM) {
      last_tangent = {(b.x - a.x) / length, (b.y - a.y) / length};
    }
  }
  emit(boundary_points.back(), last_tangent);
}

// Principal axis of an OCC guardrail outline. The outline itself is not a
// rail face: end caps and slanted closing edges would turn ego's longitudinal
// speed into a large closing speed. Without a dominant axis there is no usable
// rail direction.
bool OccGuardrailAxis(const std::vector<WorldModelLanePoint>& points,
                      geom::Point2D* axis) {
  if (points.size() < 2 || axis == nullptr) {
    return false;
  }
  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const auto& point : points) {
    mean_x += point.x;
    mean_y += point.y;
  }
  mean_x /= static_cast<double>(points.size());
  mean_y /= static_cast<double>(points.size());
  double sxx = 0.0;
  double syy = 0.0;
  double sxy = 0.0;
  for (const auto& point : points) {
    const double dx = point.x - mean_x;
    const double dy = point.y - mean_y;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
  }
  const double half_trace = 0.5 * (sxx + syy);
  const double radius =
      std::sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
  const double major = half_trace + radius;
  const double minor = std::max(0.0, half_trace - radius);
  if (!std::isfinite(major) || major <= geom::kEpsilon ||
      minor * kOccGuardrailMinAxisRatio * kOccGuardrailMinAxisRatio > major) {
    return false;
  }
  const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  *axis = geom::Point2D{std::cos(angle), std::sin(angle)};
  return true;
}

void AppendDownsampledOccGuardrail(const WorldModelOccPolygon& polygon,
                                   double x_min, double x_max,
                                   std::vector<BoundarySample>* samples) {
  if (!IsOccGuardrail(polygon) || samples == nullptr) {
    return;
  }
  WorldModelLaneLine line;
  line.type = "GUARDRAIL";
  line.points.reserve(polygon.points.size());
  for (const auto& point : polygon.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    WorldModelLanePoint lane_point;
    lane_point.x = point.x;
    lane_point.y = point.y;
    line.points.push_back(lane_point);
  }
  if (line.points.size() < 2) {
    return;
  }
  const std::size_t first = samples->size();
  AppendDownsampledBoundary(line, x_min, x_max, false, samples);
  // Outline samples share the rail direction for the dynamic closing margin;
  // a blob keeps only the base boundary margin.
  geom::Point2D axis{};
  OccGuardrailAxis(line.points, &axis);
  for (std::size_t i = first; i < samples->size(); ++i) {
    (*samples)[i].tangent = axis;
  }
}

bool SampleMovingPose(const WorldModelObstacle& obstacle, double time_sec,
                      const WorldModelObstacle::PredictionTrajectory* trajectory,
                      SamplePose* pose) {
  if (pose == nullptr) return false;
  if (obstacle.is_static) {
    *pose = {obstacle.x, obstacle.y, obstacle.heading};
    return true;
  }
  WorldModelObstacle::TrajectoryPoint point;
  if (trajectory == nullptr ||
      !SampleSelectedPredictionTrajectory(*trajectory, time_sec, &point))
    return false;
  *pose = {point.x, point.y, point.theta};
  return true;
}

bool IsVruObstacle(const WorldModelObstacle& obstacle) {
  return obstacle.type == WorldModelObstacle::ObstacleType::PEDESTRIAN ||
         obstacle.type == WorldModelObstacle::ObstacleType::BICYCLE;
}

double OccupiedObstacleBufferM(const LateralFreeLSpace& space,
                               const WorldModelObstacle& obstacle) {
  return IsVruObstacle(obstacle) && space.vru_obstacle_buffer_m >= 0.0
             ? space.vru_obstacle_buffer_m
             : space.obstacle_buffer_m;
}

void OccupyObstacleAtTime(const WorldModelObstacle& obstacle,
                          const std::vector<RefVertex>& reference,
                          double time_sec, double ego_speed_mps, double s_min,
                          double s_max, double obstacle_buffer_m,
                          double lateral_domain_m,
                          std::vector<LateralLInterval>* occupied,
                          const WorldModelObstacle::PredictionTrajectory* trajectory = nullptr,
                          const LateralLInterval* protected_l = nullptr,
                          double lateral_time_sec = -1.0) {
  SamplePose pose;
  if (!SampleMovingPose(obstacle, time_sec, trajectory, &pose)) {
    return;
  }
  // Lateral freeze: keep the box pose (l and heading) at lateral_time_sec and
  // slide it along the lead by the center s advance up to time_sec. Falls
  // back to the unfrozen pose when either center fails to project.
  double frozen_ds = 0.0;
  if (lateral_time_sec >= 0.0 && lateral_time_sec < time_sec) {
    SamplePose lateral_pose;
    double s_lateral = 0.0;
    double l_lateral = 0.0;
    double s_now = 0.0;
    double l_now = 0.0;
    if (SampleMovingPose(obstacle, lateral_time_sec, trajectory,
                         &lateral_pose) &&
        ProjectToReference(reference, lateral_pose.x, lateral_pose.y,
                           &s_lateral, &l_lateral) &&
        ProjectToReference(reference, pose.x, pose.y, &s_now, &l_now)) {
      frozen_ds = s_now - s_lateral;
      pose = lateral_pose;
    }
  }
  // Predictions are in the current vehicle frame with absolute motion. Rewind
  // along the lead (s -= v * t) so a co-moving object stays in the current
  // bumper window. Do not subtract from vehicle x: after AES the lead is
  // yawed relative to ego, and an x-shift leaks v*t*sin(heading) into l.
  const double buffer = CollisionBufferOrZero(obstacle_buffer_m);
  const double half_length = std::max(0.0, obstacle.length) * 0.5 + buffer;
  const double half_width = std::max(0.0, obstacle.width) * 0.5 + buffer;
  const geom::Polygon2D corners = geom::BuildOrientedBox(
      {pose.x, pose.y}, pose.heading, half_length, half_width);
  if (corners.empty()) {
    return;
  }
  const double s_rewind = ego_speed_mps * time_sec - frozen_ds;
  double l_min = std::numeric_limits<double>::infinity();
  double l_max = -std::numeric_limits<double>::infinity();
  bool in_window = false;
  for (const auto& corner : corners) {
    double s = 0.0;
    double l = 0.0;
    if (!ProjectToReference(reference, corner.x, corner.y, &s, &l)) {
      continue;
    }
    const double s_rel = s - s_rewind;
    if (s_rel < s_min || s_rel > s_max) {
      continue;
    }
    in_window = true;
    l_min = std::min(l_min, l);
    l_max = std::max(l_max, l);
  }
  if (in_window) {
    AddObstacleOccupied(l_min, l_max, lateral_domain_m, protected_l, occupied);
  }
}

// Crossing when the predicted center displacement over [0, end_time_sec]
// makes at least crossing_heading_deg with the lead. Unprojectable
// trajectories count as crossing so they keep the unfrozen occupancy.
bool IsCrossingTrajectory(
    const WorldModelObstacle& obstacle, const std::vector<RefVertex>& reference,
    const WorldModelObstacle::PredictionTrajectory& trajectory,
    double end_time_sec, double crossing_heading_deg) {
  SamplePose start_pose;
  SamplePose end_pose;
  double start_s = 0.0;
  double start_l = 0.0;
  double end_s = 0.0;
  double end_l = 0.0;
  if (!SampleMovingPose(obstacle, 0.0, &trajectory, &start_pose) ||
      !SampleMovingPose(obstacle, end_time_sec, &trajectory, &end_pose) ||
      !ProjectToReference(reference, start_pose.x, start_pose.y, &start_s,
                          &start_l) ||
      !ProjectToReference(reference, end_pose.x, end_pose.y, &end_s, &end_l)) {
    return true;
  }
  const double angle_deg =
      std::atan2(std::fabs(end_l - start_l), std::fabs(end_s - start_s)) *
      180.0 / M_PI;
  return angle_deg >= crossing_heading_deg;
}

void OccupyBoundaries(const WorldModel& world_model,
                      const std::vector<RefVertex>& reference, double s_min,
                      double s_max, double x_min, double x_max,
                      double lateral_domain_m, double boundary_buffer_m,
                      const EgoModel& ego_model, double ego_front_x_m,
                      double ego_half_width_m, double closing_time_sec,
                      double virtual_boundary_extension_m,
                      const geom::Point2D* leader_position,
                      LateralFreeLSpace* result,
                      std::vector<LateralLInterval>* occupied) {
  const auto passed_lead_path = BuildPassedLeadPath(reference, leader_position);
  std::vector<BoundarySample> samples;
  samples.reserve(32);
  for (const auto& line : world_model.QueryLaneLines()) {
    if (!IsRoadBoundaryLine(line)) {
      continue;
    }
    AppendDownsampledBoundary(line, x_min, x_max, false, &samples);
    if (LeaderCrossedVirtualBoundary(line, passed_lead_path)) {
      // Ignore ALL virtual samples of this line, before windowing and across
      // every virtual run. Hard samples (if mixed) remain independent limits.
      if (result != nullptr) {
        result->ignored_virtual_boundary_ids.push_back(line.id);
      }
      continue;
    }
    WorldModelLaneLine virtual_run;
    virtual_run.type = line.type;
    virtual_run.source = line.source;
    const auto flush_virtual_run = [&]() {
      AppendDownsampledBoundary(virtual_run, x_min, x_max, true, &samples);
      virtual_run.points.clear();
    };
    for (const auto& point : line.points) {
      if (IsVirtualBoundaryPoint(point) && std::isfinite(point.x) &&
          std::isfinite(point.y)) {
        virtual_run.points.push_back(point);
      } else if (!virtual_run.points.empty()) {
        flush_virtual_run();
      }
    }
    flush_virtual_run();
  }
  if (world_model.HasProcessedOccPolygons()) {
    for (const auto& polygon : world_model.QueryProcessedOccPolygons()) {
      AppendDownsampledOccGuardrail(polygon, x_min, x_max, &samples);
    }
  }
  if (result != nullptr) {
    result->boundary_sample_count = static_cast<int>(samples.size());
  }
  double left_l = std::numeric_limits<double>::infinity();
  double right_l = -std::numeric_limits<double>::infinity();
  bool has_left = false;
  bool has_right = false;
  const auto& ego = ego_model.State();
  const double vx = ego_model.SpeedMpsOr(0.0);
  const bool dynamic_margin_enabled =
      ego_model.HasState() && std::isfinite(closing_time_sec) &&
      closing_time_sec > 0.0 && std::isfinite(vx) &&
      std::isfinite(ego.lateral_speed_mps) && std::isfinite(ego.yaw_rate);
  for (const auto& sample : samples) {
    double s = 0.0;
    double l = 0.0;
    geom::Point2D ref_normal;
    if (!ProjectToReference(reference, sample.point.x, sample.point.y, &s, &l,
                            &ref_normal)) {
      continue;
    }
    if (s < s_min || s > s_max) {
      continue;
    }
    // Explicit road-edge semantics survive projection across LEAD and any
    // inward margin. Untyped boundaries/OCC guardrails keep the geometric
    // fallback because they do not carry a left/right road-edge identity.
    const bool left = sample.side == BoundarySide::LEFT ||
                      (sample.side == BoundarySide::UNKNOWN && l >= 0.0);
    if (dynamic_margin_enabled && !sample.is_virtual) {
      geom::Point2D outward{-sample.tangent.y, sample.tangent.x};
      const double alignment =
          outward.x * ref_normal.x + outward.y * ref_normal.y;
      // Degenerate/perpendicular segments have no usable lateral normal.
      if (std::fabs(alignment) > geom::kEpsilon) {
        const double sign = (left ? 1.0 : -1.0) *
                            (alignment > 0.0 ? 1.0 : -1.0);
        outward.x *= sign;
        outward.y *= sign;
        const double corner_y = left ? ego_half_width_m : -ego_half_width_m;
        const double corner_vx = vx - ego.yaw_rate * corner_y;
        const double corner_vy =
            ego.lateral_speed_mps + ego.yaw_rate * ego_front_x_m;
        const double closing_speed = std::max(
            0.0, corner_vx * outward.x + corner_vy * outward.y);
        const double extra = closing_time_sec * closing_speed;
        if (extra > 0.0 && std::isfinite(extra)) {
          double shifted_s = 0.0;
          double shifted_l = l;
          if (ProjectToReference(reference,
                                 sample.point.x - extra * outward.x,
                                 sample.point.y - extra * outward.y,
                                 &shifted_s, &shifted_l)) {
            l = shifted_l;
          }
        }
      }
    }
    // Physical edges shrink passable inward; virtual edges allow a bounded
    // outward extension. Apply per sample so hard limits always take precedence.
    const double outward_offset = sample.is_virtual
                                      ? virtual_boundary_extension_m
                                      : -boundary_buffer_m;
    l += (left ? 1.0 : -1.0) * outward_offset;
    if (left) {
      has_left = true;
      left_l = std::min(left_l, l);
    } else {
      has_right = true;
      right_l = std::max(right_l, l);
    }
  }
  if (result != nullptr) {
    result->has_left_boundary = has_left;
    result->has_right_boundary = has_right;
  }
  if (has_left) {
    AddOccupied(left_l, lateral_domain_m, lateral_domain_m, occupied);
  }
  if (has_right) {
    AddOccupied(-lateral_domain_m, right_l, lateral_domain_m, occupied);
  }
}

const std::vector<WorldModelObstacle>& ObstaclesForFreeL(
    const WorldModel& world_model) {
  if (world_model.HasProcessedPredictionObstacles()) {
    return world_model.QueryProcessedPredictionObstacles();
  }
  static const std::vector<WorldModelObstacle> kEmpty;
  return kEmpty;
}

bool IsPrimaryDebugObstacle(const WorldModelObstacle& obstacle) {
  return obstacle.is_debug_obstacle == kPrimaryDebugObstacle;
}

}  // namespace

LateralFreeLSpace BuildLateralFreeLSpace(const WorldModel& world_model,
                                         const EgoModel& ego_model,
                                         double ego_front_x_m,
                                         double ego_rear_x_m,
                                         double ego_half_width_m,
                                         double lat_search_buffer_m,
                                         double lat_search_min_width_m,
                                         double obstacle_buffer_m,
                                         double lateral_domain_m,
                                         double boundary_buffer_m,
                                         double boundary_closing_time_sec,
                                         double front_window_min_m,
                                         double vru_obstacle_buffer_m,
                                         double dynamic_horizon_sec,
                                         double vru_dynamic_horizon_sec,
                                         double lateral_horizon_sec,
                                         double vru_lateral_horizon_sec,
                                         double crossing_heading_deg,
                                         double virtual_boundary_extension_m,
                                         const geom::Point2D* leader_position,
                                         double no_boundary_side_domain_m) {
  LateralFreeLSpace result;
  const auto positive_or = [](double value, double fallback) {
    return std::isfinite(value) && value > 0.0 ? value : fallback;
  };
  const double vehicle_horizon_sec =
      positive_or(dynamic_horizon_sec, kDefaultHorizonSec);
  const double vru_horizon_sec =
      positive_or(vru_dynamic_horizon_sec, vehicle_horizon_sec);
  result.horizon_sec = std::max(vehicle_horizon_sec, vru_horizon_sec);
  // Non-positive lateral horizon disables the freeze (VRU: vehicle value).
  const double vehicle_lateral_horizon_sec =
      positive_or(lateral_horizon_sec, -1.0);
  const double vru_lateral_horizon_sec_used =
      positive_or(vru_lateral_horizon_sec, vehicle_lateral_horizon_sec);
  result.lateral_horizon_sec = vehicle_lateral_horizon_sec;
  result.vru_lateral_horizon_sec = vru_lateral_horizon_sec_used;
  result.crossing_heading_deg = crossing_heading_deg;
  result.sample_dt_sec = kSampleDtSec;
  result.window_back_m = kRearWindowM;
  result.ego_half_width_m = std::max(0.0, ego_half_width_m);
  result.lat_search_buffer_m = std::max(0.0, lat_search_buffer_m);
  result.lat_search_min_width_m = std::max(0.0, lat_search_min_width_m);
  result.obstacle_buffer_m = CollisionBufferOrZero(obstacle_buffer_m);
  result.vru_obstacle_buffer_m =
      std::isfinite(vru_obstacle_buffer_m) && vru_obstacle_buffer_m >= 0.0
          ? vru_obstacle_buffer_m
          : -1.0;
  result.lateral_domain_m =
      (std::isfinite(lateral_domain_m) && lateral_domain_m > 0.0)
          ? lateral_domain_m
          : kDefaultLateralDomainM;
  if (!world_model.HasLeadReferenceLine()) {
    result.invalid_reason = "no lead reference line";
    return result;
  }
  const std::vector<RefVertex> reference =
      BuildReferenceFromPolyline(world_model.QueryLeadReferenceLine());
  result.ref_point_count = static_cast<int>(reference.size());
  if (reference.size() < 2) {
    result.invalid_reason = "lead reference line too short";
    return result;
  }
  double ego_s = 0.0;
  double ego_l = 0.0;
  if (!ProjectToReference(reference, 0.0, 0.0, &ego_s, &ego_l)) {
    result.invalid_reason = "ego projection failed";
    return result;
  }
  double front_s = ego_s;
  double front_l = 0.0;
  double rear_s = ego_s;
  double rear_l = 0.0;
  if (!ProjectToReference(reference, ego_front_x_m, 0.0, &front_s, &front_l) ||
      !ProjectToReference(reference, ego_rear_x_m, 0.0, &rear_s, &rear_l)) {
    result.invalid_reason = "ego bumper projection failed";
    return result;
  }
  if (rear_s > front_s) {
    std::swap(rear_s, front_s);
  }
  const double speed_mps = std::fabs(ego_model.SpeedMpsOr(0.0));
  const double front_min_m =
      (std::isfinite(front_window_min_m) && front_window_min_m >= 0.0)
          ? front_window_min_m
          : kDefaultFrontWindowMinM;
  result.ego_s_m = ego_s;
  result.ego_l_m = ego_l;
  result.window_front_m =
      std::max(front_min_m, speed_mps * kFrontWindowTimeSec);
  const double static_window_front_m =
      std::max(front_min_m, speed_mps * kStaticFrontWindowTimeSec);
  const double s_min = rear_s - result.window_back_m;
  const double s_max = front_s + result.window_front_m;
  const double static_s_max = front_s + static_window_front_m;
  const double x_min =
      std::min(ego_rear_x_m, ego_front_x_m) - result.window_back_m - kBoundaryXPadM;
  const double x_max =
      std::max(ego_rear_x_m, ego_front_x_m) + static_window_front_m + kBoundaryXPadM;

  std::vector<const WorldModelObstacle*> moving;
  std::vector<const WorldModelObstacle*> static_obstacles;
  for (const auto& obstacle : ObstaclesForFreeL(world_model)) {
    if (!IsPrimaryDebugObstacle(obstacle)) {
      continue;
    }
    if (obstacle.is_static) {
      static_obstacles.push_back(&obstacle);
    } else {
      if (!obstacle.collision_prediction_cached ||
          obstacle.collision_prediction_trajectories.empty()) {
        result.invalid_reason = "selected obstacle prediction unavailable";
        return result;
      }
      moving.push_back(&obstacle);
    }
  }
  result.moving_obstacle_count = static_cast<int>(moving.size());

  // Preserve a usable interval around the actual ego center after the later
  // half-width/buffer inset and minimum-width filter. This applies only to
  // each currently rear vehicle, never to the combined occupied union.
  const double protected_half_width =
      result.ego_half_width_m + result.lat_search_buffer_m +
      0.5 * std::max(kMinIntervalM, result.lat_search_min_width_m) + kMinIntervalM;
  const LateralLInterval protected_l{ego_l - protected_half_width,
                                    ego_l + protected_half_width};

  std::vector<LateralLInterval> occupied;
  occupied.reserve(moving.size() * 11 + static_obstacles.size() + 4);
  // Road edges and guardrails are static constraints: use the same 3s
  // spatial window as static obstacles, including the coarse x prefilter.
  OccupyBoundaries(world_model, reference, s_min, static_s_max, x_min, x_max,
                   result.lateral_domain_m,
                   CollisionBufferOrZero(boundary_buffer_m),
                   ego_model, ego_front_x_m, result.ego_half_width_m,
                   boundary_closing_time_sec,
                   std::isfinite(virtual_boundary_extension_m) &&
                           virtual_boundary_extension_m >= 0.0
                       ? virtual_boundary_extension_m
                       : 1.0,
                   leader_position, &result, &occupied);
  // Static obstacles: current pose only (t = 0), 3s spatial window.
  for (const auto* obstacle : static_obstacles) {
    const auto* protection =
        IsRearVehicle(*obstacle, ego_rear_x_m) ? &protected_l : nullptr;
    OccupyObstacleAtTime(*obstacle, reference, /*time_sec=*/0.0, speed_mps,
                         s_min, static_s_max,
                         OccupiedObstacleBufferM(result, *obstacle),
                         result.lateral_domain_m, &occupied, nullptr, protection);
  }
  // Ceil so an off-grid horizon end (e.g. 2.5 s) is still sampled exactly.
  const int sample_count =
      static_cast<int>(std::ceil(result.horizon_sec / kSampleDtSec - 1.0e-6)) +
      1;
  result.sample_count = sample_count;
  for (const auto* obstacle : moving) {
    const auto* protection =
        IsRearVehicle(*obstacle, ego_rear_x_m) ? &protected_l : nullptr;
    const auto& collision = obstacle->collision_info;
    const bool is_vru = IsVruObstacle(*obstacle);
    const double horizon_sec = is_vru ? vru_horizon_sec : vehicle_horizon_sec;
    const double end_time_sec =
        collision.has_collision && std::isfinite(collision.ttc_sec) &&
                collision.ttc_sec >= 0.0
            ? std::min(horizon_sec,
                       collision.ttc_sec + kPostCollisionProjectionSec)
            : horizon_sec;
    // After the lateral horizon, l stays frozen while s keeps following the
    // prediction. Crossing trajectories keep their full lateral motion.
    const double type_lateral_horizon_sec =
        is_vru ? vru_lateral_horizon_sec_used : vehicle_lateral_horizon_sec;
    const bool lateral_freeze_enabled =
        type_lateral_horizon_sec > 0.0 &&
        type_lateral_horizon_sec < horizon_sec;
    for (const auto& trajectory : obstacle->collision_prediction_trajectories) {
      bool freeze = false;
      if (lateral_freeze_enabled) {
        if (IsCrossingTrajectory(*obstacle, reference, trajectory,
                                 end_time_sec, crossing_heading_deg)) {
          ++result.crossing_trajectory_count;
        } else {
          freeze = true;
          ++result.lateral_frozen_trajectory_count;
        }
      }
      for (int index = 0; index < sample_count; ++index) {
        // Project through 0.5 s after the upstream first contact, capped at
        // the per-type dynamic horizon.
        // Include the exact cutoff pose even between grid samples.
        const double time_sec = std::min(index * kSampleDtSec, end_time_sec);
        const double lateral_time_sec =
            freeze ? std::min(time_sec, type_lateral_horizon_sec) : time_sec;
        OccupyObstacleAtTime(*obstacle, reference, time_sec, speed_mps, s_min,
                             s_max, OccupiedObstacleBufferM(result, *obstacle),
                             result.lateral_domain_m, &occupied, &trajectory,
                             protection, lateral_time_sec);
        if (time_sec >= end_time_sec) {
          break;
        }
      }
    }
  }
  result.occupied = MergeOccupied(std::move(occupied));
  // Do not invent physical occupancy for unknown road extent. Instead cap the
  // complement domain independently on each side before the vehicle inset.
  const double no_boundary_domain_m =
      std::min(result.lateral_domain_m,
               positive_or(no_boundary_side_domain_m,
                           kDefaultNoBoundarySideDomainM));
  const double domain_min = result.has_right_boundary
                                ? -result.lateral_domain_m
                                : -no_boundary_domain_m;
  const double domain_max = result.has_left_boundary
                                ? result.lateral_domain_m
                                : no_boundary_domain_m;
  // Keep every in-domain gap for debug; lat_search uses at most one per side.
  result.passable = ComplementPassable(result.occupied, domain_min, domain_max);
  result.lat_search_space = BuildLatSearchSpace(
      result.passable, result.ego_half_width_m, result.lat_search_buffer_m,
      result.lat_search_min_width_m);
  result.valid = true;
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
