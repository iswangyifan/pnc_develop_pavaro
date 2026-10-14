/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/freespace/free_space_task.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/ego/ego_model.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

constexpr double kEpsilon = 1.0e-6;

struct PathProjection {
  bool valid = false;
  double s = 0.0;
  double l = 0.0;
  double distance_sq = std::numeric_limits<double>::infinity();
};

struct StaticObstacleSlRange {
  bool valid = false;
  double s_min = 0.0;
  double s_max = 0.0;
  double l_min = 0.0;
  double l_max = 0.0;
  std::string source_type;
  std::string source_id;
};

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

Point2D ToPoint(const WorldModelTrajectoryPoint& point) {
  return Point2D{point.x, point.y};
}

Point2D ToPoint(const WorldModelLanePoint& point) {
  return Point2D{point.x, point.y};
}

Point2D ToPoint(const WorldModelOccPoint& point) {
  return Point2D{point.x, point.y};
}

std::vector<WorldModelTrajectoryPoint> CollectFreeSpaceTrajectory(
    const EgoPredictedTrajectory& ego_predicted_trajectory) {
  const auto source = ego_predicted_trajectory.PathPointsAsTrajectory();
  std::vector<WorldModelTrajectoryPoint> trajectory;
  trajectory.reserve(source.size());
  for (const auto& point : source) {
    if (IsUsableTrajectoryPoint(point)) {
      trajectory.emplace_back(point);
    }
  }
  return trajectory;
}

bool BuildSegmentDirection(const WorldModelTrajectoryPoint& start,
                           const WorldModelTrajectoryPoint& end,
                           Point2D* direction) {
  if (direction == nullptr) {
    return false;
  }
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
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

bool ProjectPointToPath(
    const Point2D& point,
    const std::vector<WorldModelTrajectoryPoint>& trajectory,
    PathProjection* projection) {
  if (projection == nullptr || !geom::IsFinitePoint(point) ||
      trajectory.size() < 2) {
    return false;
  }

  PathProjection best;
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    const auto& start = trajectory[i - 1];
    const auto& end = trajectory[i];
    Point2D direction;
    if (!BuildSegmentDirection(start, end, &direction)) {
      continue;
    }
    const Point2D start_point = ToPoint(start);
    const Point2D end_point = ToPoint(end);
    const double segment_length_sq =
        geom::SquaredDistance(start_point, end_point);
    if (segment_length_sq <= geom::kEpsilon) {
      continue;
    }
    const double t =
        geom::Clamp(((point.x - start_point.x) *
                         (end_point.x - start_point.x) +
                     (point.y - start_point.y) *
                         (end_point.y - start_point.y)) /
                        segment_length_sq,
                    0.0, 1.0);
    const Point2D projected{
        start_point.x + t * (end_point.x - start_point.x),
        start_point.y + t * (end_point.y - start_point.y)};
    const double distance_sq = geom::SquaredDistance(point, projected);
    if (distance_sq >= best.distance_sq) {
      continue;
    }
    const Point2D normal{-direction.y, direction.x};
    best.valid = true;
    best.s = start.s + t * (end.s - start.s);
    best.l = (point.x - projected.x) * normal.x +
             (point.y - projected.y) * normal.y;
    best.distance_sq = distance_sq;
  }
  if (!best.valid) {
    return false;
  }
  *projection = best;
  return true;
}

WorldModelTrajectoryPoint InterpolateTrajectoryAtS(
    const std::vector<WorldModelTrajectoryPoint>& trajectory, double s) {
  if (trajectory.empty()) {
    return WorldModelTrajectoryPoint{};
  }
  if (trajectory.size() == 1 || s <= trajectory.front().s) {
    return trajectory.front();
  }
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    const auto& start = trajectory[i - 1];
    const auto& end = trajectory[i];
    const double s_min = std::min(start.s, end.s);
    const double s_max = std::max(start.s, end.s);
    if (s < s_min - kEpsilon || s > s_max + kEpsilon) {
      continue;
    }
    const double ds = end.s - start.s;
    const double t =
        std::fabs(ds) > kEpsilon ? geom::Clamp((s - start.s) / ds, 0.0, 1.0)
                                 : 0.0;
    WorldModelTrajectoryPoint result;
    result.x = start.x + t * (end.x - start.x);
    result.y = start.y + t * (end.y - start.y);
    result.theta =
        start.theta + t * geom::NormalizeAngle(end.theta - start.theta);
    result.kappa = start.kappa + t * (end.kappa - start.kappa);
    result.s = s;
    result.v = start.v + t * (end.v - start.v);
    result.a = start.a + t * (end.a - start.a);
    result.relative_time =
        start.relative_time + t * (end.relative_time - start.relative_time);
    return result;
  }
  return trajectory.back();
}

double TrajectoryMaxS(const std::vector<WorldModelTrajectoryPoint>& trajectory) {
  double max_s = 0.0;
  for (const auto& point : trajectory) {
    if (geom::IsFinite(point.s)) {
      max_s = std::max(max_s, point.s);
    }
  }
  return max_s;
}

bool IsRoadBoundaryType(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos;
}

int ExplicitBoundarySide(const std::string& type) {
  if (type.find("LEFT") != std::string::npos) {
    return 1;
  }
  if (type.find("RIGHT") != std::string::npos) {
    return -1;
  }
  return 0;
}

Point2D ClosestPointOnSegment(const Point2D& point, const Point2D& start,
                              const Point2D& end) {
  const double segment_length_sq = geom::SquaredDistance(start, end);
  if (segment_length_sq <= geom::kEpsilon) {
    return start;
  }
  const double t =
      geom::Clamp(((point.x - start.x) * (end.x - start.x) +
                   (point.y - start.y) * (end.y - start.y)) /
                      segment_length_sq,
                  0.0, 1.0);
  return Point2D{start.x + t * (end.x - start.x),
                 start.y + t * (end.y - start.y)};
}

bool FindRoadBoundaryAtSample(const WorldModel& world_model,
                              const FreeSpaceConfig& config,
                              const WorldModelTrajectoryPoint& sample_point,
                              int side, double* lateral) {
  if (lateral == nullptr || side == 0) {
    return false;
  }
  const Point2D center = ToPoint(sample_point);
  if (!geom::IsFinitePoint(center) || !geom::IsFinite(sample_point.theta)) {
    return false;
  }
  const Point2D forward{std::cos(sample_point.theta),
                        std::sin(sample_point.theta)};
  const Point2D normal{-forward.y, forward.x};
  const double search_window =
      std::max(0.0, config.road_boundary_search_s_window_m);
  bool found = false;
  double best_score = std::numeric_limits<double>::infinity();
  double best_lateral = 0.0;

  for (const auto& line : world_model.QueryLaneLines()) {
    if (!IsRoadBoundaryType(line.type) || line.points.size() < 2) {
      continue;
    }
    const int explicit_side = ExplicitBoundarySide(line.type);
    if (explicit_side != 0 && explicit_side != side) {
      continue;
    }
    // Pre-scan: only count hard boundary segments that are forward of
    // the sample point (within the search window).  Curb points behind
    // the vehicle (e.g. the first 9 points of right_road_boundary whose
    // curb type lies behind ego) do NOT verify the line as a physical
    // forward boundary.
    bool line_verified = false;
    for (std::size_t ci = 1; ci < line.points.size(); ++ci) {
      if (!IsHardRoadBoundarySegment(line.points[ci - 1], line.points[ci])) {
        continue;
      }
      const Point2D seg_start = ToPoint(line.points[ci - 1]);
      const Point2D seg_end = ToPoint(line.points[ci]);
      const double mid_x = (seg_start.x + seg_end.x) * 0.5;
      const double mid_y = (seg_start.y + seg_end.y) * 0.5;
      const double dx = mid_x - center.x;
      const double dy = mid_y - center.y;
      const double longitudinal = dx * forward.x + dy * forward.y;
      if (longitudinal < -search_window) {
        continue;  // behind the sample point, skip
      }
      if (longitudinal > search_window) {
        continue;  // too far ahead, skip
      }
      line_verified = true;
      break;
    }
    // Don't use a purely virtual line that has no hard segment ahead.
    if (!line_verified) {
      continue;
    }

    for (std::size_t i = 1; i < line.points.size(); ++i) {
      const Point2D start = ToPoint(line.points[i - 1]);
      const Point2D end = ToPoint(line.points[i]);
      if (!geom::IsFinitePoint(start) || !geom::IsFinitePoint(end)) {
        continue;
      }
      // Once the line is verified (has at least one hard segment), accept
      // all segments from it — virtual points at long range are still useful
      // as the line trajectory is reliable. Individual segment hardness is
      // no longer required at the segment level.
      const Point2D closest = ClosestPointOnSegment(center, start, end);
      const double dx = closest.x - center.x;
      const double dy = closest.y - center.y;
      const double longitudinal = dx * forward.x + dy * forward.y;
      if (std::fabs(longitudinal) > search_window) {
        continue;
      }
      const double candidate_lateral = dx * normal.x + dy * normal.y;
      const int inferred_side = candidate_lateral >= 0.0 ? 1 : -1;
      if (explicit_side == 0 && inferred_side != side) {
        continue;
      }
      if (side > 0 && candidate_lateral <= kEpsilon) {
        continue;
      }
      if (side < 0 && candidate_lateral >= -kEpsilon) {
        continue;
      }
      const double score =
          std::fabs(longitudinal) * 10.0 + std::fabs(candidate_lateral);
      if (score < best_score) {
        found = true;
        best_score = score;
        best_lateral = candidate_lateral;
      }
    }
  }
  if (!found) {
    return false;
  }
  *lateral = best_lateral;
  return true;
}

bool BuildPredictionObstaclePolygon(
    const WorldModelObstacle& obstacle, Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(obstacle.x) ||
      !geom::IsFinite(obstacle.y)) {
    return false;
  }
  const double half_length = obstacle.length * 0.5;
  const double half_width = obstacle.width * 0.5;
  const double heading =
      geom::IsFinite(obstacle.heading) ? obstacle.heading : 0.0;
  *polygon = geom::BuildOrientedBox(Point2D{obstacle.x, obstacle.y}, heading,
                                    half_length, half_width);
  return !polygon->empty();
}

bool BuildOccPolygon(const WorldModelOccPolygon& occ_polygon,
                     Polygon2D* polygon) {
  if (polygon == nullptr) {
    return false;
  }
  polygon->clear();
  polygon->reserve(occ_polygon.points.size());
  for (const auto& point : occ_polygon.points) {
    const Point2D converted = ToPoint(point);
    if (geom::IsFinitePoint(converted)) {
      polygon->emplace_back(converted);
    }
  }
  return !polygon->empty();
}

bool BuildObstacleSlRange(
    const Polygon2D& polygon,
    const std::vector<WorldModelTrajectoryPoint>& trajectory,
    const FreeSpaceConfig& config, const std::string& source_type,
    const std::string& source_id, StaticObstacleSlRange* range) {
  if (range == nullptr || polygon.empty()) {
    return false;
  }
  StaticObstacleSlRange result;
  result.valid = true;
  result.s_min = std::numeric_limits<double>::infinity();
  result.s_max = -std::numeric_limits<double>::infinity();
  result.l_min = std::numeric_limits<double>::infinity();
  result.l_max = -std::numeric_limits<double>::infinity();
  result.source_type = source_type;
  result.source_id = source_id;

  for (const auto& point : polygon) {
    PathProjection projection;
    if (!ProjectPointToPath(point, trajectory, &projection)) {
      continue;
    }
    result.s_min = std::min(result.s_min, projection.s);
    result.s_max = std::max(result.s_max, projection.s);
    result.l_min = std::min(result.l_min, projection.l);
    result.l_max = std::max(result.l_max, projection.l);
  }
  if (!std::isfinite(result.s_min) || !std::isfinite(result.s_max) ||
      !std::isfinite(result.l_min) || !std::isfinite(result.l_max)) {
    return false;
  }
  const double longitudinal_margin =
      std::max(0.0, config.obstacle_longitudinal_margin_m);
  const double lateral_margin =
      std::max(0.0, config.obstacle_lateral_margin_m);
  result.s_min -= longitudinal_margin;
  result.s_max += longitudinal_margin;
  result.l_min -= lateral_margin;
  result.l_max += lateral_margin;
  *range = result;
  return true;
}

std::vector<StaticObstacleSlRange> CollectStaticObstacleSlRanges(
    const WorldModel& world_model,
    const FreeSpaceConfig& config,
    const std::vector<WorldModelTrajectoryPoint>& trajectory,
    bool include_occ_polygons) {
  std::vector<StaticObstacleSlRange> ranges;
  for (const auto& obstacle :
       world_model.QueryProcessedPredictionObstacles()) {
    if (!obstacle.is_static) {
      continue;
    }
    Polygon2D polygon;
    if (!BuildPredictionObstaclePolygon(obstacle, &polygon)) {
      continue;
    }
    StaticObstacleSlRange range;
    if (BuildObstacleSlRange(polygon, trajectory, config, "prediction",
                             std::to_string(obstacle.id), &range)) {
      ranges.emplace_back(range);
    }
  }

  if (!include_occ_polygons) {
    return ranges;
  }
  const auto& occ_polygons = world_model.QueryProcessedOccPolygons();
  for (std::size_t i = 0; i < occ_polygons.size(); ++i) {
    const auto& occ_polygon = occ_polygons[i];
    if (!occ_polygon.is_static) {
      continue;
    }
    Polygon2D polygon;
    if (!BuildOccPolygon(occ_polygon, &polygon)) {
      continue;
    }
    const std::string id =
        occ_polygon.has_id ? std::to_string(occ_polygon.id)
                           : std::to_string(i);
    StaticObstacleSlRange range;
    if (BuildObstacleSlRange(polygon, trajectory, config, "occ", id, &range)) {
      ranges.emplace_back(range);
    }
  }
  return ranges;
}

void AddIntervalIfWideEnough(double l_min, double l_max,
                             double min_width_m,
                             std::vector<FreeSpaceLateralInterval>* intervals) {
  if (intervals == nullptr) {
    return;
  }
  if (l_max - l_min <= std::max(kEpsilon, min_width_m)) {
    return;
  }
  FreeSpaceLateralInterval interval;
  interval.l_min = l_min;
  interval.l_max = l_max;
  intervals->emplace_back(interval);
}

std::vector<FreeSpaceLateralInterval> SubtractBlockedIntervals(
    double road_right_l, double road_left_l,
    const std::vector<FreeSpaceBlockedInterval>& blocked_intervals,
    double min_free_interval_width_m) {
  std::vector<FreeSpaceLateralInterval> free_intervals;
  AddIntervalIfWideEnough(road_right_l, road_left_l, min_free_interval_width_m,
                          &free_intervals);

  for (const auto& blocked : blocked_intervals) {
    const double blocked_min =
        std::max(road_right_l, std::min(blocked.l_min, blocked.l_max));
    const double blocked_max =
        std::min(road_left_l, std::max(blocked.l_min, blocked.l_max));
    if (blocked_max <= blocked_min + kEpsilon) {
      continue;
    }
    std::vector<FreeSpaceLateralInterval> next_free;
    for (const auto& free_interval : free_intervals) {
      if (blocked_max <= free_interval.l_min + kEpsilon ||
          blocked_min >= free_interval.l_max - kEpsilon) {
        next_free.emplace_back(free_interval);
        continue;
      }
      AddIntervalIfWideEnough(free_interval.l_min, blocked_min,
                              min_free_interval_width_m, &next_free);
      AddIntervalIfWideEnough(blocked_max, free_interval.l_max,
                              min_free_interval_width_m, &next_free);
    }
    free_intervals.swap(next_free);
  }
  return free_intervals;
}

bool ContainsLateral(const FreeSpaceLateralInterval& interval, double l) {
  return interval.l_min <= l + kEpsilon && interval.l_max >= l - kEpsilon;
}

double DistanceFromLateralToBlockedIntervals(
    double l, const std::vector<FreeSpaceBlockedInterval>& blocked_intervals) {
  double min_distance = std::numeric_limits<double>::infinity();
  for (const auto& blocked : blocked_intervals) {
    const double l_min = std::min(blocked.l_min, blocked.l_max);
    const double l_max = std::max(blocked.l_min, blocked.l_max);
    if (l >= l_min - kEpsilon && l <= l_max + kEpsilon) {
      return 0.0;
    }
    min_distance = std::min(
        min_distance, std::min(std::fabs(l - l_min), std::fabs(l - l_max)));
  }
  return min_distance;
}

void FinalizeSampleIntervals(double min_free_interval_width_m,
                             FreeSpaceSample* sample) {
  if (sample == nullptr) {
    return;
  }
  std::sort(sample->blocked_intervals.begin(), sample->blocked_intervals.end(),
            [](const FreeSpaceBlockedInterval& lhs,
               const FreeSpaceBlockedInterval& rhs) {
              return lhs.l_min < rhs.l_min;
            });
  sample->free_intervals = SubtractBlockedIntervals(
      sample->road_right_l, sample->road_left_l, sample->blocked_intervals,
      min_free_interval_width_m);
  sample->center_clearance_m =
      DistanceFromLateralToBlockedIntervals(0.0, sample->blocked_intervals);
  bool center_free = false;
  for (const auto& interval : sample->free_intervals) {
    if (ContainsLateral(interval, 0.0)) {
      center_free = true;
    }
    const double width = interval.l_max - interval.l_min;
    if (width > sample->widest_interval_width_m) {
      sample->widest_interval_width_m = width;
      sample->widest_interval = interval;
    }
  }
  const bool center_inside_road =
      sample->road_right_l <= kEpsilon && sample->road_left_l >= -kEpsilon;
  sample->center_blocked = center_inside_road && !center_free;
}

}  // namespace

FreeSpaceTask::FreeSpaceTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FreeSpaceTask";
}

bool FreeSpaceTask::Init() { return true; }

void FreeSpaceTask::Reset() {}

bool FreeSpaceTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr ||
      injector_->internal() == nullptr) {
    return false;
  }

  const auto& config = injector_->internal()->config();
  const auto& free_space_config = config.free_space;
  auto* world_model = frame->mutable_world_model();
  auto* freespace = &world_model->freespace;
  *freespace = FreeSpace{};
  if (!free_space_config.enabled) {
    freespace->invalid_reason = "freespace disabled";
    return true;
  }

  const auto trajectory =
      CollectFreeSpaceTrajectory(frame->ego_model().PredictedTrajectory());
  if (trajectory.size() < 2) {
    freespace->invalid_reason = "planning trajectory is unavailable";
    world_model->issues.emplace_back(ModelIssue{
        "FREESPACE_PLANNING_TRAJECTORY_UNAVAILABLE",
        freespace->invalid_reason, "freespace", "trajectory_point_count",
        static_cast<double>(trajectory.size()), "count", 0.0});
    return true;
  }

  const double step_m = std::max(0.1, free_space_config.sample_step_m);
  const double max_s =
      std::min(std::max(0.0, free_space_config.max_consider_path_s_m),
               TrajectoryMaxS(trajectory));
  if (max_s <= kEpsilon) {
    freespace->invalid_reason = "planning trajectory has no forward horizon";
    world_model->issues.emplace_back(ModelIssue{
        "FREESPACE_NO_FORWARD_HORIZON", freespace->invalid_reason,
        "freespace", "forward_horizon", max_s, "m", 0.0});
    return true;
  }

  const auto obstacle_ranges = CollectStaticObstacleSlRanges(
      *world_model, free_space_config, trajectory,
      config.free_space.occ_enabled);
  freespace->sample_step_m = step_m;
  freespace->max_s_m = max_s;
  freespace->static_obstacle_count = obstacle_ranges.size();

  bool has_valid_sample = false;
  for (double s = 0.0; s <= max_s + kEpsilon; s += step_m) {
    const auto point = InterpolateTrajectoryAtS(trajectory, std::min(s, max_s));
    FreeSpaceSample sample;
    sample.s = point.s;
    sample.x = point.x;
    sample.y = point.y;
    sample.theta = point.theta;

    double left_l = 0.0;
    double right_l = 0.0;
    const bool has_left = FindRoadBoundaryAtSample(
        *world_model, free_space_config, point, 1, &left_l);
    const bool has_right = FindRoadBoundaryAtSample(
        *world_model, free_space_config, point, -1, &right_l);
    // Accept boundary if at least one side is found.  Road departure /
    // freespace prediction checks each side independently, so both sides
    // are not required.  The missing side is set to a generous default so
    // that free_intervals cover the full passable range.
    if (has_left || has_right) {
      sample.has_road_boundary = true;
      sample.road_left_l = has_left ? left_l : 1.0e9;
      sample.road_right_l = has_right ? right_l : -1.0e9;
    } else if (free_space_config.use_default_boundary_when_missing) {
      freespace->used_default_road_boundary = true;
      sample.has_road_boundary = false;
      sample.road_left_l = std::max(free_space_config.default_left_boundary_l_m,
                                    free_space_config.default_right_boundary_l_m);
      sample.road_right_l = std::min(free_space_config.default_left_boundary_l_m,
                                     free_space_config.default_right_boundary_l_m);
    } else {
      sample.valid = false;
      sample.invalid_reason = "road boundary is unavailable";
      freespace->samples.emplace_back(sample);
      continue;
    }

    if (sample.road_left_l <= sample.road_right_l + kEpsilon) {
      sample.valid = false;
      sample.invalid_reason = "road boundary lateral range is invalid";
      freespace->samples.emplace_back(sample);
      continue;
    }

    for (const auto& obstacle : obstacle_ranges) {
      if (sample.s < obstacle.s_min - kEpsilon ||
          sample.s > obstacle.s_max + kEpsilon) {
        continue;
      }
      const double blocked_l_min =
          std::max(sample.road_right_l, obstacle.l_min);
      const double blocked_l_max =
          std::min(sample.road_left_l, obstacle.l_max);
      if (blocked_l_max <= blocked_l_min + kEpsilon) {
        continue;
      }
      FreeSpaceBlockedInterval blocked;
      blocked.l_min = blocked_l_min;
      blocked.l_max = blocked_l_max;
      blocked.source_type = obstacle.source_type;
      blocked.source_id = obstacle.source_id;
      sample.blocked_intervals.emplace_back(blocked);
    }

    sample.valid = true;
    FinalizeSampleIntervals(free_space_config.min_free_interval_width_m,
                            &sample);
    if (sample.center_blocked) {
      freespace->center_corridor_blocked = true;
      freespace->nearest_center_blocked_s =
          std::min(freespace->nearest_center_blocked_s, sample.s);
    }
    has_valid_sample = true;
    freespace->samples.emplace_back(sample);
  }

  freespace->valid = has_valid_sample;
  if (!freespace->valid) {
    freespace->invalid_reason = "no valid freespace sample";
    world_model->issues.emplace_back(ModelIssue{
        "FREESPACE_NO_VALID_SAMPLE", freespace->invalid_reason,
        "freespace", "valid_sample_count", 0.0, "count", 0.0});
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
