/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_road_departure_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

enum class LateralDir { kNone = 0, kLeft = 1, kRight = 2 };

// PlanningSnapshot.ipts_function_mode: IPTS_PLATOON_FOLLOW_MODE.
constexpr uint32_t kIptsPlatoonFollowMode = 2;

struct VehiclePoint {
  double x = 0.0;
  double y = 0.0;
  bool from_trailer = false;
};

LateralDir DetermineLateralDir(const Frame& frame) {
  const auto& ego = frame.ego_model().State();
  if (!ego.valid || !std::isfinite(ego.lateral_speed_mps)) {
    return LateralDir::kNone;
  }
  constexpr double kLatSpeedThresholdMps = 0.1;
  if (ego.lateral_speed_mps > kLatSpeedThresholdMps) {
    return LateralDir::kLeft;
  }
  if (ego.lateral_speed_mps < -kLatSpeedThresholdMps) {
    return LateralDir::kRight;
  }
  return LateralDir::kNone;
}

bool Contains(const std::string& value, const std::string& pattern) {
  return value.find(pattern) != std::string::npos;
}

bool IsRoadBoundaryType(const std::string& type) {
  return Contains(type, "ROAD_BOUNDARY") || Contains(type, "CURB") ||
         Contains(type, "GUARDRAIL");
}

int ExplicitBoundarySide(const std::string& type) {
  if (Contains(type, "LEFT")) {
    return 1;
  }
  if (Contains(type, "RIGHT")) {
    return -1;
  }
  return 0;
}

geom::Point2D WorldToVehicle(const geom::Point2D& world, const EgoState& ego) {
  const double dx = world.x - ego.loc_x;
  const double dy = world.y - ego.loc_y;
  const double c = std::cos(ego.loc_heading);
  const double s = std::sin(ego.loc_heading);
  return geom::Point2D{dx * c + dy * s, -dx * s + dy * c};
}

void AppendPolygonVertices(const geom::Polygon2D& polygon, const EgoState& ego,
                           bool convert_from_world, bool from_trailer,
                           std::vector<VehiclePoint>* vertices) {
  if (vertices == nullptr) {
    return;
  }
  for (const auto& point : polygon) {
    if (!geom::IsFinitePoint(point)) {
      continue;
    }
    const geom::Point2D vehicle =
        convert_from_world ? WorldToVehicle(point, ego) : point;
    if (!std::isfinite(vehicle.x) || !std::isfinite(vehicle.y)) {
      continue;
    }
    vertices->push_back(VehiclePoint{vehicle.x, vehicle.y, from_trailer});
  }
}

std::vector<VehiclePoint> CollectEgoEdges(const Frame& frame,
                                          double ego_half_width_m) {
  std::vector<VehiclePoint> vertices;
  const bool has_ego = frame.ego_model().HasState();
  const auto& world_model = frame.world_model();
  if (has_ego && world_model.HasEgoRegionMap()) {
    const auto& ego = frame.ego_model().State();
    const auto& regions = world_model.QueryEgoRegionMap();
    AppendPolygonVertices(regions.tractor_polygon, ego, true, false, &vertices);
    // Trailer: only allow boundary crossing on the side matching lateral
    // movement.  Trailer articulation from TrailerDetection is often wrong
    // during lane change, which falsely trips the opposite-side road edge.
    AppendPolygonVertices(regions.trailer_polygon, ego, true, true, &vertices);
  }
  if (vertices.empty()) {
    const double half_width = std::max(0.0, ego_half_width_m);
    vertices.push_back(VehiclePoint{0.0, half_width});
    vertices.push_back(VehiclePoint{0.0, -half_width});
  }
  return vertices;
}

bool InterpolateYAtX(const WorldModelLaneLine& line, double target_x,
                     double max_abs_x_m, double* y_at_x) {
  if (y_at_x == nullptr || line.points.size() < 2) {
    return false;
  }

  double best_abs_x = std::numeric_limits<double>::infinity();
  double best_y = 0.0;
  bool found = false;
  const auto consider_point = [&](const WorldModelLanePoint& point) {
    if (!IsHardRoadBoundaryPoint(point)) {
      return;
    }
    const double abs_x = std::fabs(point.x - target_x);
    if (abs_x < best_abs_x) {
      best_abs_x = abs_x;
      best_y = point.y;
      found = true;
    }
  };
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& previous = line.points[i - 1];
    const auto& current = line.points[i];
    if (!std::isfinite(previous.x) || !std::isfinite(previous.y) ||
        !std::isfinite(current.x) || !std::isfinite(current.y)) {
      continue;
    }

    consider_point(previous);
    consider_point(current);

    if (!IsHardRoadBoundarySegment(previous, current)) {
      continue;
    }

    const double min_x = std::min(previous.x, current.x);
    const double max_x = std::max(previous.x, current.x);
    if (target_x >= min_x && target_x <= max_x &&
        std::fabs(current.x - previous.x) > 1.0e-6) {
      const double ratio = (target_x - previous.x) / (current.x - previous.x);
      *y_at_x = previous.y + ratio * (current.y - previous.y);
      return true;
    }
  }

  if (found && best_abs_x <= max_abs_x_m) {
    *y_at_x = best_y;
    return true;
  }
  return false;
}

bool FindLaneBoundaryY(const WorldModel& world_model, double target_x,
                       const PlanningMonitorConfig& config, int side,
                       double* y_at_x,
                       const WorldModelLaneLine** matched_line = nullptr) {
  if (y_at_x == nullptr || side == 0) {
    return false;
  }
  bool found = false;
  double best_y = side > 0 ? std::numeric_limits<double>::infinity()
                           : -std::numeric_limits<double>::infinity();
  for (const auto& line : world_model.QueryLaneLines()) {
    if (!IsRoadBoundaryType(line.type)) {
      continue;
    }
    const int explicit_side = ExplicitBoundarySide(line.type);
    if (explicit_side != 0 && explicit_side != side) {
      continue;
    }
    double y = 0.0;
    if (!InterpolateYAtX(line, target_x, config.road_departure_max_abs_sample_x_m,
                         &y)) {
      continue;
    }
    if (std::fabs(y) > config.road_departure_max_abs_boundary_l_m) {
      continue;
    }
    const int inferred_side = y >= 0.0 ? 1 : -1;
    if (explicit_side == 0 && inferred_side != side) {
      continue;
    }
    if (side > 0 && y <= 0.0) {
      continue;
    }
    if (side < 0 && y >= 0.0) {
      continue;
    }
    // Innermost physical edge on this side.
    if (side > 0 && y < best_y) {
      found = true;
      best_y = y;
      if (matched_line != nullptr) *matched_line = &line;
    } else if (side < 0 && y > best_y) {
      found = true;
      best_y = y;
      if (matched_line != nullptr) *matched_line = &line;
    }
  }
  if (!found) {
    return false;
  }
  *y_at_x = best_y;
  return true;
}

// Clearance between the current body and the measured road boundary on each
// side, over the same vertices the lane-boundary channel judges. Both sides have
// to be measured and the whole body still between them, otherwise the corridor
// argument does not hold and the caller must not relax anything.
bool MeasureNarrowCorridor(const Frame& frame,
                           const PlanningMonitorConfig& config,
                           double ego_half_width_m, double* left_room_m,
                           double* right_room_m) {
  if (left_room_m == nullptr || right_room_m == nullptr) {
    return false;
  }
  *left_room_m = 0.0;
  *right_room_m = 0.0;
  const auto& world_model = frame.world_model();
  if (!world_model.HasLaneLines()) {
    return false;
  }
  double min_left = std::numeric_limits<double>::infinity();
  double min_right = std::numeric_limits<double>::infinity();
  bool judged = false;
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    double left_y = 0.0;
    double right_y = 0.0;
    if (!FindLaneBoundaryY(world_model, vertex.x, config, 1, &left_y) ||
        !FindLaneBoundaryY(world_model, vertex.x, config, -1, &right_y)) {
      continue;
    }
    min_left = std::min(min_left, left_y - vertex.y);
    min_right = std::min(min_right, vertex.y - right_y);
    judged = true;
  }
  if (!judged) {
    return false;
  }
  *left_room_m = min_left;
  *right_room_m = min_right;
  return min_left >= 0.0 && min_right >= 0.0;
}

void AppendGuardrailYsAtX(const std::vector<WorldModelOccPoint>& points,
                          double target_x, double max_abs_x_m,
                          std::vector<double>* ys) {
  if (ys == nullptr || points.size() < 2) {
    return;
  }
  double best_abs_x = std::numeric_limits<double>::infinity();
  double nearest_y = 0.0;
  bool found_nearest = false;
  const auto consider_segment = [&](const WorldModelOccPoint& previous,
                                     const WorldModelOccPoint& current) {
    if (!std::isfinite(previous.x) || !std::isfinite(previous.y) ||
        !std::isfinite(current.x) || !std::isfinite(current.y)) {
      return;
    }
    const auto consider_point = [&](const WorldModelOccPoint& point) {
      const double abs_x = std::fabs(point.x - target_x);
      if (abs_x < best_abs_x) {
        best_abs_x = abs_x;
        nearest_y = point.y;
        found_nearest = true;
      }
    };
    consider_point(previous);
    consider_point(current);
    const double min_x = std::min(previous.x, current.x);
    const double max_x = std::max(previous.x, current.x);
    if (target_x < min_x || target_x > max_x ||
        std::fabs(current.x - previous.x) <= 1.0e-6) {
      return;
    }
    const double ratio = (target_x - previous.x) / (current.x - previous.x);
    ys->push_back(previous.y + ratio * (current.y - previous.y));
  };
  for (std::size_t i = 1; i < points.size(); ++i) {
    consider_segment(points[i - 1], points[i]);
  }
  if (points.size() >= 3) {
    consider_segment(points.back(), points.front());
  }
  if (ys->empty() && found_nearest && best_abs_x <= max_abs_x_m) {
    ys->push_back(nearest_y);
  }
}

bool FindOccGuardrailY(const WorldModel& world_model, double target_x,
                       const PlanningMonitorConfig& config, int side,
                       double* y_at_x,
                       const WorldModelOccPolygon** matched_polygon = nullptr) {
  if (y_at_x == nullptr || side == 0 ||
      !world_model.HasProcessedOccPolygons()) {
    return false;
  }
  bool found = false;
  double best_y = side > 0 ? std::numeric_limits<double>::infinity()
                           : -std::numeric_limits<double>::infinity();
  for (const auto& polygon : world_model.QueryProcessedOccPolygons()) {
    if (!IsOccGuardrail(polygon)) {
      continue;
    }
    std::vector<double> ys;
    AppendGuardrailYsAtX(polygon.points, target_x,
                         config.road_departure_max_abs_sample_x_m, &ys);
    for (const double y : ys) {
      if (std::fabs(y) > config.road_departure_max_abs_boundary_l_m) {
        continue;
      }
      const int inferred_side = y >= 0.0 ? 1 : -1;
      if (inferred_side != side) {
        continue;
      }
      if (side > 0 && y < best_y) {
        found = true;
        best_y = y;
        if (matched_polygon != nullptr) *matched_polygon = &polygon;
      } else if (side < 0 && y > best_y) {
        found = true;
        best_y = y;
        if (matched_polygon != nullptr) *matched_polygon = &polygon;
      }
    }
  }
  if (!found) {
    return false;
  }
  *y_at_x = best_y;
  return true;
}

const FreeSpaceSample* NearestFreespaceSample(const FreeSpace& freespace,
                                              double max_abs_s_m) {
  const FreeSpaceSample* best = nullptr;
  double best_abs_s = std::numeric_limits<double>::infinity();
  for (const auto& sample : freespace.samples) {
    if (!sample.valid || !sample.has_road_boundary || !std::isfinite(sample.s)) {
      continue;
    }
    const double abs_s = std::fabs(sample.s);
    if (abs_s > max_abs_s_m) {
      continue;
    }
    if (abs_s < best_abs_s) {
      best_abs_s = abs_s;
      best = &sample;
    }
  }
  return best;
}

}  // namespace

void PlannerRoadDepartureCheck::Reset() {
  consecutive_hit_frames_ = 0;
  leader_untrust_ = BoundaryUntrustWindow{};
}

void PlannerRoadDepartureCheck::AddBoundaryHit(
    const BoundaryHit& hit, std::vector<BoundaryHit>* hits) {
  const auto duplicate = std::find_if(hits->begin(), hits->end(),
      [&](const BoundaryHit& other) {
        return hit.lane == other.lane && hit.guardrail == other.guardrail &&
               hit.side == other.side;
      });
  if (duplicate == hits->end()) hits->push_back(hit);
}

bool PlannerRoadDepartureCheck::EvaluateLaneBoundary(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, std::string* side, double* exceed_m,
    std::vector<BoundaryHit>* hits) const {
  const auto& world_model = frame.world_model();
  if (!world_model.HasLaneLines()) {
    return false;
  }
  const double margin = config.road_departure_margin_m;
  const LateralDir lateral_dir = DetermineLateralDir(frame);
  bool hit = false;
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    // Trailer vertices: only allow boundary crossing on the side matching
    // lateral movement direction. During lane changes, incorrect trailer
    // articulation can falsely place vertices on the opposite side, causing
    // false road-departure triggers.
    const bool allow_left =
        !vertex.from_trailer || lateral_dir == LateralDir::kLeft;
    const bool allow_right =
        !vertex.from_trailer || lateral_dir == LateralDir::kRight;

    if (allow_left) {
      double left_y = 0.0;
      const WorldModelLaneLine* boundary = nullptr;
      if (FindLaneBoundaryY(world_model, vertex.x, config, 1, &left_y, &boundary) &&
          vertex.y >= left_y - margin) {
        if (!hit && side != nullptr) {
          *side = "left";
        }
        if (!hit && exceed_m != nullptr) {
          *exceed_m = vertex.y - left_y;
        }
        if (hits == nullptr) return true;
        AddBoundaryHit({boundary, nullptr, 1}, hits);
        hit = true;
      }
    }
    if (allow_right) {
      double right_y = 0.0;
      const WorldModelLaneLine* boundary = nullptr;
      if (FindLaneBoundaryY(world_model, vertex.x, config, -1, &right_y, &boundary) &&
          vertex.y <= right_y + margin) {
        if (!hit && side != nullptr) {
          *side = "right";
        }
        if (!hit && exceed_m != nullptr) {
          *exceed_m = right_y - vertex.y;
        }
        if (hits == nullptr) return true;
        AddBoundaryHit({boundary, nullptr, -1}, hits);
        hit = true;
      }
    }
  }
  return hit;
}

bool PlannerRoadDepartureCheck::EvaluateFreespace(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, std::string* side, double* exceed_m) const {
  const auto& freespace = frame.world_model().freespace;
  if (!freespace.valid || freespace.used_default_road_boundary) {
    return false;
  }
  const FreeSpaceSample* sample = NearestFreespaceSample(
      freespace, config.road_departure_max_freespace_s_m);
  if (sample == nullptr) {
    return false;
  }
  const double margin = config.road_departure_margin_m;
  const LateralDir lateral_dir = DetermineLateralDir(frame);
  double tractor_left_edge = -std::numeric_limits<double>::infinity();
  double tractor_right_edge = std::numeric_limits<double>::infinity();
  double trailer_left_edge = -std::numeric_limits<double>::infinity();
  double trailer_right_edge = std::numeric_limits<double>::infinity();
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    if (vertex.from_trailer) {
      trailer_left_edge = std::max(trailer_left_edge, vertex.y);
      trailer_right_edge = std::min(trailer_right_edge, vertex.y);
    } else {
      tractor_left_edge = std::max(tractor_left_edge, vertex.y);
      tractor_right_edge = std::min(tractor_right_edge, vertex.y);
    }
  }
  // Trailer edges only contribute on the side matching lateral movement.
  // When direction is unclear (kNone), trailer does not contribute at all.
  const double left_edge =
      (lateral_dir == LateralDir::kLeft)
          ? std::max(tractor_left_edge, trailer_left_edge)
          : tractor_left_edge;
  const double right_edge =
      (lateral_dir == LateralDir::kRight)
          ? std::min(tractor_right_edge, trailer_right_edge)
          : tractor_right_edge;
  if (left_edge >= sample->road_left_l - margin) {
    if (side != nullptr) {
      *side = "left";
    }
    if (exceed_m != nullptr) {
      *exceed_m = left_edge - sample->road_left_l;
    }
    return true;
  }
  if (right_edge <= sample->road_right_l + margin) {
    if (side != nullptr) {
      *side = "right";
    }
    if (exceed_m != nullptr) {
      *exceed_m = sample->road_right_l - right_edge;
    }
    return true;
  }
  return false;
}

bool PlannerRoadDepartureCheck::EvaluateOccGuardrail(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, std::string* side, double* exceed_m,
    std::vector<BoundaryHit>* hits) const {
  const auto& world_model = frame.world_model();
  if (!world_model.HasProcessedOccPolygons()) {
    return false;
  }
  const double margin = config.road_departure_occ_guardrail_margin_m;
  const LateralDir lateral_dir = DetermineLateralDir(frame);
  bool hit = false;
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    const bool allow_left =
        !vertex.from_trailer || lateral_dir == LateralDir::kLeft;
    const bool allow_right =
        !vertex.from_trailer || lateral_dir == LateralDir::kRight;

    if (allow_left) {
      double left_y = 0.0;
      const WorldModelOccPolygon* boundary = nullptr;
      if (FindOccGuardrailY(world_model, vertex.x, config, 1, &left_y, &boundary) &&
          vertex.y >= left_y - margin) {
        if (!hit && side != nullptr) {
          *side = "left";
        }
        if (!hit && exceed_m != nullptr) {
          *exceed_m = vertex.y - left_y;
        }
        if (hits == nullptr) return true;
        AddBoundaryHit({nullptr, boundary, 1}, hits);
        hit = true;
      }
    }
    if (allow_right) {
      double right_y = 0.0;
      const WorldModelOccPolygon* boundary = nullptr;
      if (FindOccGuardrailY(world_model, vertex.x, config, -1, &right_y, &boundary) &&
          vertex.y <= right_y + margin) {
        if (!hit && side != nullptr) {
          *side = "right";
        }
        if (!hit && exceed_m != nullptr) {
          *exceed_m = right_y - vertex.y;
        }
        if (hits == nullptr) return true;
        AddBoundaryHit({nullptr, boundary, -1}, hits);
        hit = true;
      }
    }
  }
  return hit;
}

std::vector<PlannerRoadDepartureCheck::BoundaryHit>
PlannerRoadDepartureCheck::CollectBoundaryCandidates(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m,
    const EgoPredictedTrajectory* extra_trajectory) const {
  std::vector<BoundaryHit> candidates;
  const auto& ego = frame.ego_model();
  const EgoPredictedTrajectory* yaw_rate =
      ego.HasYawRatePredictedTrajectory() ? &ego.YawRatePredictedTrajectory()
                                          : nullptr;
  const bool has_extra =
      extra_trajectory != nullptr && extra_trajectory->HasTimeTrajectory();
  if (yaw_rate == nullptr && !has_extra) return candidates;
  geom::Aabb2D body_bounds;
  const auto include_horizon = [&](const EgoPredictedHorizonBounds& bounds) {
    if (!bounds.valid) return;
    geom::ExpandAabb(geom::Point2D{bounds.min_x, bounds.min_y}, &body_bounds);
    geom::ExpandAabb(geom::Point2D{bounds.max_x, bounds.max_y}, &body_bounds);
  };
  // Union the swept envelope of one trajectory into the body AABB. Only the
  // broad phase uses this, so a superset is harmless: the exact per-corner
  // check below still decides.
  const auto include_trajectory = [&](const EgoPredictedTrajectory& predicted) {
    include_horizon(predicted.horizon_tractor_bounds);
    include_horizon(predicted.horizon_trailer_bounds);
    for (const auto& sample : predicted.trajectory_samples) {
      if (!std::isfinite(sample.relative_time) || sample.relative_time <= 0.0) {
        continue;
      }
      if (!predicted.horizon_tractor_bounds.valid) {
        if (!sample.tractor_polygon.empty()) {
          geom::ExpandAabb(sample.tractor_polygon, &body_bounds);
        } else if (std::isfinite(sample.x) && std::isfinite(sample.y) &&
                   std::isfinite(sample.theta)) {
          const double nx =
              -std::sin(sample.theta) * std::max(0.0, ego_half_width_m);
          const double ny =
              std::cos(sample.theta) * std::max(0.0, ego_half_width_m);
          geom::ExpandAabb(geom::Point2D{sample.x + nx, sample.y + ny},
                           &body_bounds);
          geom::ExpandAabb(geom::Point2D{sample.x - nx, sample.y - ny},
                           &body_bounds);
        }
      }
      if (!predicted.horizon_trailer_bounds.valid && sample.trailer_valid) {
        geom::ExpandAabb(sample.trailer_polygon, &body_bounds);
      }
    }
  };
  if (yaw_rate != nullptr) {
    include_trajectory(*yaw_rate);
  }
  if (has_extra) {
    include_trajectory(*extra_trajectory);
  }
  // Include the current body so a sample already beyond the edge is not
  // culled merely because its own AABB no longer touches that edge.
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    geom::ExpandAabb(geom::Point2D{vertex.x, vertex.y}, &body_bounds);
  }
  if (!body_bounds.valid) return candidates;
  // Preserve the precise check's endpoint interpolation allowance in x;
  // only the independent upgrade margin expands the lateral bounds.
  const auto intersects_body = [&](const geom::Aabb2D& edge, double margin) {
    const double x_pad = std::max(0.0, config.road_departure_max_abs_sample_x_m);
    const double y_pad = std::max(0.0, margin);
    return edge.valid &&
        edge.max_x >= body_bounds.min_x - x_pad &&
        edge.min_x <= body_bounds.max_x + x_pad &&
        edge.max_y >= body_bounds.min_y - y_pad &&
        edge.min_y <= body_bounds.max_y + y_pad;
  };
  const auto& world = frame.world_model();
  if (world.HasLaneLines()) {
    for (const auto& line : world.QueryLaneLines()) {
      if (!IsRoadBoundaryType(line.type)) continue;
      geom::Aabb2D edge;
      for (const auto& point : line.points) {
        if (IsHardRoadBoundaryPoint(point)) {
          geom::ExpandAabb(geom::Point2D{point.x, point.y}, &edge);
        }
      }
      if (!intersects_body(edge, config.road_departure_upgrade_margin_m)) continue;
      const int side = ExplicitBoundarySide(line.type);
      if (side >= 0 && edge.max_y > 0.0) AddBoundaryHit({&line, nullptr, 1}, &candidates);
      if (side <= 0 && edge.min_y < 0.0) AddBoundaryHit({&line, nullptr, -1}, &candidates);
    }
  }
  if (config.road_departure_predicted_occ_guardrail_enabled &&
      world.HasProcessedOccPolygons()) {
    for (const auto& rail : world.QueryProcessedOccPolygons()) {
      if (!IsOccGuardrail(rail)) continue;
      geom::Aabb2D edge;
      for (const auto& point : rail.points) {
        geom::ExpandAabb(geom::Point2D{point.x, point.y}, &edge);
      }
      if (!intersects_body(edge, config.road_departure_occ_guardrail_upgrade_margin_m)) continue;
      if (edge.max_y > 0.0) AddBoundaryHit({nullptr, &rail, 1}, &candidates);
      if (edge.min_y < 0.0) AddBoundaryHit({nullptr, &rail, -1}, &candidates);
    }
  }
  return candidates;
}

bool PlannerRoadDepartureCheck::EvaluateTrajectoryDeparture(
    const EgoPredictedTrajectory& trajectory, const Frame& frame,
    const PlanningMonitorConfig& config, const std::vector<BoundaryHit>& hits,
    double ego_half_width_m, double deductible_buffer_m,
    double max_abs_sample_x_m, double max_ttc_sec,
    std::string* side, double* exceed_m, double* ttc_sec,
    std::string* source) const {
  if (!trajectory.HasTimeTrajectory()) {
    return false;
  }
  // Only samples up to max_ttc_sec may produce a hit. The yaw-rate channel
  // reports through road_departure_prediction_report_ttc_sec (it passes 1e9 and
  // keeps its existing out-of-window filtering in Check()), while the planning
  // channel must be judged over the same window: its trajectory spans the full
  // ego horizon, and a boundary that is only reached at 2.5~4 s used to be
  // enough to report plan risk, which systematically weakened the cross-check.
  const double horizon_limit =
      (max_ttc_sec > 0.0 && std::isfinite(max_ttc_sec))
          ? max_ttc_sec
          : std::numeric_limits<double>::infinity();
  // The predicted/planned corners are already inflated by the collision buffer,
  // so comparing them against the configured margin made the effective margin
  // config + buffer (0.15 + 0.2 = 0.35 m): a body still a few centimetres
  // inside the line reported a departure. Remove that double count so the
  // margin means what it says and the reported exceed is a true-body exceed.
  // The caller passes 0 to keep the legacy inflated-corner semantics.
  const double deductible_m = std::isfinite(deductible_buffer_m)
      ? std::max(0.0, deductible_buffer_m)
      : 0.0;
  const LateralDir lateral_dir = DetermineLateralDir(frame);

  double earliest_ttc = std::numeric_limits<double>::infinity();
  std::string hit_side;
  std::string hit_source;
  double hit_exceed = 0.0;

  // Only refine physical boundaries retained by the predicted-body broad phase.
  // `inflated` tells whether the corner came from the predicted body polygon
  // (already grown by ego_geometry.collision_buffer_m) or from the lateral-edge
  // fallback (raw ego half width, no buffer). Only the inflated corners may
  // have the buffer removed again, otherwise the fallback would be
  // under-sensitive by one buffer.
  const auto consider_corner = [&](const geom::Point2D& corner,
                                   bool from_trailer, bool inflated,
                                   double time_sec) {
    if (time_sec >= earliest_ttc) {
      return;  // an earlier hit already dominates
    }
    const double corner_buffer_m = inflated ? deductible_m : 0.0;
    // The margin must be compared against the true body outline, never against
    // an inflated one. `max(0, margin - buffer)` silently replaced a 0.15 m
    // margin with the 0.2 m collision buffer, so the test degenerated into
    // "the inflated corner touches the line": at 12 km/h a body still 16 cm
    // inside the line escalated to IMMINENT and armed ELKA on an
    // inflation-only touch. The inflation is now removed from the corner
    // (body_y below) and the margin keeps its configured meaning.
    const double lane_margin =
        std::max(0.0, config.road_departure_upgrade_margin_m);
    const double guardrail_margin = std::max(
        0.0, config.road_departure_occ_guardrail_upgrade_margin_m);
    const bool allow_left =
        !from_trailer || lateral_dir == LateralDir::kLeft;
    const bool allow_right =
        !from_trailer || lateral_dir == LateralDir::kRight;
    for (const auto& hit : hits) {
      const bool left = hit.side > 0;
      if ((left && !allow_left) || (!left && !allow_right)) continue;
      double boundary_y = left ? std::numeric_limits<double>::infinity()
                               : -std::numeric_limits<double>::infinity();
      if (hit.lane != nullptr) {
        if (!InterpolateYAtX(*hit.lane, corner.x,
                             max_abs_sample_x_m,
                             &boundary_y)) continue;
      } else if (hit.guardrail != nullptr) {
        std::vector<double> ys;
        AppendGuardrailYsAtX(hit.guardrail->points, corner.x,
                             max_abs_sample_x_m, &ys);
        for (const double y : ys) {
          if (std::fabs(y) > config.road_departure_max_abs_boundary_l_m ||
              (left ? y <= 0.0 : y >= 0.0)) continue;
          boundary_y = left ? std::min(boundary_y, y)
                            : std::max(boundary_y, y);
        }
      }
      if (!std::isfinite(boundary_y) ||
          std::fabs(boundary_y) > config.road_departure_max_abs_boundary_l_m ||
          (left ? boundary_y <= 0.0 : boundary_y >= 0.0)) continue;
      const double margin = hit.lane != nullptr ? lane_margin : guardrail_margin;
      // True body outline: the inflation grows the polygon outwards, so
      // subtracting it moves the corner back towards the ego centre.
      const double body_y =
          corner.y - (left ? corner_buffer_m : -corner_buffer_m);
      if (left ? body_y >= boundary_y - margin
               : body_y <= boundary_y + margin) {
        earliest_ttc = time_sec;
        hit_side = left ? "left" : "right";
        hit_source = hit.lane != nullptr ? "predicted_lane_boundary"
                                         : "predicted_occ_guardrail";
        // Signed exceed on the true body outline.
        hit_exceed = left ? body_y - boundary_y : boundary_y - body_y;
        return;
      }
    }
  };

  for (const auto& sample : trajectory.trajectory_samples) {
    if (!std::isfinite(sample.relative_time) || sample.relative_time <= 0.0) {
      continue;
    }
    // Outside the evaluation window: samples are time-ordered, so stop here.
    if (sample.relative_time > horizon_limit) {
      break;
    }
    // Samples are time-ordered; once an earlier hit exists, later samples
    // cannot improve the earliest TTC.
    if (sample.relative_time >= earliest_ttc) {
      break;
    }
    if (!sample.tractor_polygon.empty()) {
      for (const auto& corner : sample.tractor_polygon) {
        if (!geom::IsFinitePoint(corner)) {
          continue;
        }
        consider_corner(corner, false, /*inflated=*/true,
                        sample.relative_time);
      }
      if (sample.trailer_valid && !sample.trailer_polygon.empty()) {
        for (const auto& corner : sample.trailer_polygon) {
          if (!geom::IsFinitePoint(corner)) {
            continue;
          }
          consider_corner(corner, true, /*inflated=*/true,
                          sample.relative_time);
        }
      }
    } else if (std::isfinite(sample.x) && std::isfinite(sample.y) &&
               std::isfinite(sample.theta)) {
      // Fallback when the body polygon is unavailable: approximate the body
      // with its two lateral edges at the sample pose.
      const double half_width = std::max(0.0, ego_half_width_m);
      const double nx = -std::sin(sample.theta);
      const double ny = std::cos(sample.theta);
      consider_corner(geom::Point2D{sample.x + half_width * nx,
                                    sample.y + half_width * ny},
                      false, /*inflated=*/false, sample.relative_time);
      consider_corner(geom::Point2D{sample.x - half_width * nx,
                                    sample.y - half_width * ny},
                      false, /*inflated=*/false, sample.relative_time);
    }
  }

  if (!std::isfinite(earliest_ttc)) {
    return false;
  }
  if (side != nullptr) {
    *side = hit_side;
  }
  if (exceed_m != nullptr) {
    *exceed_m = hit_exceed;
  }
  if (ttc_sec != nullptr) {
    *ttc_sec = earliest_ttc;
  }
  if (source != nullptr) {
    *source = hit_source;
  }
  return true;
}

bool PlannerRoadDepartureCheck::EvaluatePredictedDeparture(
    const Frame& frame, const PlanningMonitorConfig& config,
    const std::vector<BoundaryHit>& hits, double ego_half_width_m,
    double predicted_body_buffer_m, std::string* side, double* exceed_m,
    double* ttc_sec, std::string* source) const {
  const auto& ego = frame.ego_model();
  if (!ego.HasYawRatePredictedTrajectory()) {
    return false;
  }
  const double body_buffer_m = std::isfinite(predicted_body_buffer_m)
      ? std::max(0.0, predicted_body_buffer_m)
      : 0.0;
  const double deductible_m = config.road_departure_predicted_deduct_body_buffer
      ? body_buffer_m
      : 0.0;
  return EvaluateTrajectoryDeparture(
      ego.YawRatePredictedTrajectory(), frame, config, hits, ego_half_width_m,
      deductible_m, config.road_departure_max_abs_sample_x_m,
      /*max_ttc_sec=*/1.0e9, side, exceed_m, ttc_sec, source);
}

PlanningMonitorCheckResult PlannerRoadDepartureCheck::Check(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, double predicted_body_buffer_m,
    double planning_body_buffer_m) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_road_departure";
  if (!config.road_departure_enabled) {
    consecutive_hit_frames_ = 0;
    leader_untrust_ = BoundaryUntrustWindow{};
    return result;
  }

  // A physical road boundary the LEAD vehicle has already driven across
  // cannot be a real road edge ahead of the ego. Evaluate the window once per
  // frame; it only gates the lane-line channels below (freespace and OCC
  // guardrails are independent of lane projection and stay untouched).
  leader_untrust_ = ComputeLeaderBoundaryUntrust(frame, config);

  std::string side;
  double exceed_m = 0.0;
  const bool lane_hit =
      EvaluateLaneBoundary(frame, config, ego_half_width_m, &side, &exceed_m,
                           nullptr);
  std::string freespace_side;
  double freespace_exceed_m = 0.0;
  const bool freespace_hit = EvaluateFreespace(
      frame, config, ego_half_width_m, &freespace_side, &freespace_exceed_m);
  std::string guardrail_side;
  double guardrail_exceed_m = 0.0;
  const bool guardrail_hit = EvaluateOccGuardrail(
      frame, config, ego_half_width_m, &guardrail_side, &guardrail_exceed_m,
      nullptr);

  // Narrow-corridor geometry, judged every frame from the measured boundaries
  // rather than only on a confirming frame: it describes where the vehicle is
  // right now, and a held replay must be capped by the corridor of the current
  // frame, not by the one that produced the replayed payload.
  double corridor_left_room_m = 0.0;
  double corridor_right_room_m = 0.0;
  const bool corridor_measured = MeasureNarrowCorridor(
      frame, config, ego_half_width_m, &corridor_left_room_m,
      &corridor_right_room_m);
  const double corridor_room_limit_m = std::max(
      0.0, config.road_departure_narrow_corridor_max_side_clearance_m);
  const bool corridor_narrow =
      config.road_departure_narrow_corridor_enabled && corridor_measured &&
      corridor_left_room_m <= corridor_room_limit_m &&
      corridor_right_room_m <= corridor_room_limit_m;

  // Future departure can independently produce evidence before the current
  // body reaches the alarm margin. No prediction work when upgrades are off.
  // The planning trajectory participates in the broad phase as well, so both
  // trajectories are judged against the same candidate boundary set.
  //
  // plan_enabled is the single switch for the whole cross-check. With it off the
  // check must reproduce the legacy verdict exactly: yaw-rate channel only, no
  // delay and no severity cap. Every decision below is ANDed with it rather
  // than deriving it indirectly, so the disabled path cannot drift.
  const bool plan_enabled = config.road_departure_plan_cross_check_enabled;
  const bool plan_available =
      plan_enabled && frame.ego_model().HasPlanningTrajectory();
  const auto boundary_hits = config.road_departure_upgrade_enabled
      ? CollectBoundaryCandidates(
            frame, config, ego_half_width_m,
            plan_available
                ? &frame.ego_model().PlanningEgoPredictedTrajectory()
                : nullptr)
      : std::vector<BoundaryHit>{};
  std::string pred_side;
  double pred_exceed_m = 0.0;
  double pred_ttc_sec = 1.0e9;
  std::string pred_source;
  const bool pred_detected = config.road_departure_upgrade_enabled &&
      !boundary_hits.empty() && EvaluatePredictedDeparture(
          frame, config, boundary_hits, ego_half_width_m,
          predicted_body_buffer_m, &pred_side, &pred_exceed_m, &pred_ttc_sec,
          &pred_source);
  // A prediction that is still seconds ahead is not a departure: the yaw-rate
  // extrapolation spans the full ego horizon, so an ungated margin is met by
  // any persistent yaw rate above ~1 deg/s. Only hits inside the report window
  // raise the alarm/evidence; beyond it the current-body channels decide.
  const double report_ttc_sec = config.road_departure_prediction_report_ttc_sec;
  const bool pred_hit = pred_detected &&
      (!(report_ttc_sec > 0.0) || pred_ttc_sec <= report_ttc_sec);
  // Publish the raw channel verdict before any delay decision: the debug block
  // has to show the TTC this frame actually computed, not only the delayed
  // outcome, otherwise a frame reported as "plan clear" looks like it had no
  // TTC at all.
  result.raw_predicted_hit = pred_hit;
  result.raw_predicted_ttc_sec = pred_detected ? pred_ttc_sec : 1.0e9;
  result.raw_predicted_exceed_m = pred_detected ? pred_exceed_m : 0.0;

  // --- Planning-trajectory cross-check (dual-trajectory gate for ELKA) ---
  // The yaw-rate channel extrapolates the current rate, so on a curve entry it
  // reports the outer front corner leaving the lane while the main function is
  // already steering back. The planning trajectory is the trajectory the
  // vehicle is actually about to drive, so its own boundary verdict is the
  // stronger statement. It is used only to DEFER escalation, never to drop the
  // evidence: when the plan is missing the check degrades to plan_risk = true,
  // i.e. the old behaviour, so an absent plan can never create a blind spot.
  std::string plan_side;
  double plan_exceed_m = 0.0;
  double plan_ttc_sec = 1.0e9;
  std::string plan_source;
  bool plan_risk = true;
  if (plan_available && !boundary_hits.empty()) {
    const double plan_buffer_m =
        (std::isfinite(planning_body_buffer_m) && planning_body_buffer_m >= 0.0)
            ? planning_body_buffer_m
            : predicted_body_buffer_m;
    // The planning trajectory was baked with its own (larger) collision buffer
    // = collision_buffer_m + planning_ego_buffer_add_m(speed). Deducting only
    // collision_buffer_m would leave this channel 0.1 m more sensitive than
    // the yaw-rate channel and make the two verdicts incomparable.
    const double plan_deductible_m =
        config.road_departure_predicted_deduct_body_buffer
            ? (std::isfinite(plan_buffer_m) ? std::max(0.0, plan_buffer_m)
                                            : 0.0)
            : 0.0;
    // Judge the plan over the same window the yaw-rate channel reports in.
    // Without this the planning trajectory (full 4 s horizon) reported a
    // boundary reached at 2.5~4 s as plan risk, so a perfectly safe plan kept
    // the gate from ever deferring an escalation.
    const double plan_window_ttc_sec =
        report_ttc_sec > 0.0 ? report_ttc_sec : 1.0e9;
    // The plan channel samples boundaries through its own (tighter) x
    // fallback window: borrowing a hard point's y across a long virtual
    // stretch reported risk for a plan that turns back inside the line before
    // reaching that point, defeating the cross-check.
    plan_risk = EvaluateTrajectoryDeparture(
        frame.ego_model().PlanningEgoPredictedTrajectory(), frame, config,
        boundary_hits, ego_half_width_m, plan_deductible_m,
        config.road_departure_plan_max_abs_sample_x_m,
        plan_window_ttc_sec, &plan_side, &plan_exceed_m, &plan_ttc_sec,
        &plan_source);
  } else if (plan_available && config.road_departure_upgrade_enabled) {
    // Plan present and no candidate boundary survived the broad phase: the
    // planning body cannot reach any physical edge, so it is clear.
    plan_risk = false;
  }
  // Publish the plan verdict before the consecutive-frame gate: the debug
  // block must explain the first frames of an episode too, not just the frames
  // that already passed confirmation. With the feature disabled nothing was
  // evaluated, so report "no plan risk" instead of the fail-safe default --
  // otherwise a disabled gate reads as if the plan had declared risk.
  result.plan_trajectory_available = plan_available;
  result.plan_trajectory_risk = plan_enabled ? plan_risk : false;
  result.plan_ttc_sec = plan_ttc_sec;
  result.plan_exceed_m = plan_exceed_m;
  // A freespace or OCC-guardrail edge is a hard obstacle next to the body, not
  // a measured lane edge, so the "nowhere to steer" argument does not apply to
  // it and the narrow-corridor suppression must never reach those channels.
  const bool hard_source_hit =
      freespace_hit || guardrail_hit ||
      (pred_detected && pred_source == "predicted_occ_guardrail");
  result.narrow_corridor_clearance_valid = corridor_measured;
  result.narrow_left_room_m = corridor_left_room_m;
  result.narrow_right_room_m = corridor_right_room_m;
  result.narrow_corridor_no_escape = corridor_narrow && !hard_source_hit;

  const bool raw_hit = lane_hit || freespace_hit || guardrail_hit || pred_hit;
  if (!lane_hit && freespace_hit) {
    side = freespace_side;
    exceed_m = freespace_exceed_m;
  } else if (!lane_hit && !freespace_hit && guardrail_hit) {
    side = guardrail_side;
    exceed_m = guardrail_exceed_m;
  }
  const char* source = "lane_boundary";
  if (!lane_hit && freespace_hit) {
    source = "freespace";
  } else if (!lane_hit && guardrail_hit) {
    source = "occ_guardrail";
  }
  if (pred_hit) {
    side = pred_side;
    exceed_m = pred_exceed_m;
    source = pred_source.c_str();
  }

  // The untrust window only applies to channels derived from the measured lane
  // geometry. A freespace or OCC-guardrail hit keeps its full severity.
  const bool lane_channel_winning =
      pred_hit ? pred_source == "predicted_lane_boundary" : lane_hit;
  bool geometry_untrusted = false;
  if (lane_channel_winning && !side.empty()) {
    const int sign = side == "left" ? 1 : -1;
    // Station of the reported hit: the ego origin for a current-body channel,
    // the predicted corner for the prediction channel. Only a hit inside the
    // window is untrusted; a stretch of boundary the LEAD never reached is not
    // certified by it.
    const double hit_x_m =
        pred_hit ? frame.ego_model().SpeedMpsOr(0.0) * pred_ttc_sec : 0.0;
    geometry_untrusted =
        IsBoundaryPointUntrusted(leader_untrust_, sign, hit_x_m);
  }

  const std::size_t required =
      std::max<std::size_t>(1, config.road_departure_consecutive_frames);
  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }
  if (consecutive_hit_frames_ < required) {
    return result;
  }

  // Planning-trajectory cross-check ("delayed escalation").
  //
  //   yaw-rate hit + plan hit inside the IMMINENT window
  //       -> escalate on the normal thresholds, CRITICAL still possible
  //   yaw-rate hit + plan clear (no hit, or only after that window)
  //       -> hold at WARNING until the TTC reaches
  //          road_departure_plan_clear_ttc_sec (1.0 s), then escalate.
  //          1.7 s -> 1.0 s is about 7 frames at 10 Hz, so the TTC itself is
  //          the delay and no frame counter is needed. Severity is capped at
  //          IMMINENT because CRITICAL is reserved for a departure the plan
  //          also sees.
  //
  // A deferred frame still reports triggered = true: the HMI alarm and the
  // ledger evidence are unchanged, only predicted_ttc_sec stays unset so
  // RecordIssue() cannot promote it.
  const bool current_body_hit_now =
      lane_hit || freespace_hit || guardrail_hit;
  // The planning trajectory is drawn from the planned path, not from the ego's
  // actual pose. "The plan keeps the lane" is only a valid statement while the
  // ego is actually tracking it: with a large tracking error the planned body
  // starts somewhere the vehicle is not, and deferring on it would be the
  // monitored function vetoing the monitor.
  const auto& primary_driver = frame.primary_driver_model();
  const bool plan_tracking_trusted =
      primary_driver.HasControlAdjustedPlanningTrajectory() &&
      primary_driver.HasTrackingError() &&
      std::isfinite(primary_driver.tracking_lateral_error_m) &&
      std::fabs(primary_driver.tracking_lateral_error_m) <=
          std::max(0.0,
                   config.road_departure_plan_trust_max_tracking_error_m);
  // A plan verdict is only usable when the trajectory exists AND the ego is
  // actually following it. Either condition failing falls back to the old
  // behaviour (no delay), so a missing or ignored plan can never create a blind
  // spot.
  const bool plan_verdict_usable = plan_available && plan_tracking_trusted;
  // Both channels are judged inside the SAME IMMINENT window: a planning hit
  // later than that window is as good as no hit, because the yaw-rate channel
  // could not have escalated on it either.
  const double plan_window_ttc_sec =
      std::max(0.0, config.road_departure_plan_imminent_ttc_sec);
  const bool plan_risk_inside_window =
      plan_verdict_usable && plan_risk && std::isfinite(plan_ttc_sec) &&
      (!(plan_window_ttc_sec > 0.0) || plan_ttc_sec <= plan_window_ttc_sec);
  // The plan is the safer verdict when it has no hit at all, or reaches a
  // boundary only after the window the yaw-rate channel escalates in.
  const bool plan_is_safer =
      plan_enabled && plan_verdict_usable && !plan_risk_inside_window;
  const bool defer_due_to_plan =
      plan_is_safer && pred_hit && !current_body_hit_now &&
      !geometry_untrusted;
  const double plan_clear_ttc_sec =
      std::max(0.0, config.road_departure_plan_clear_ttc_sec);
  // A clear plan only buys the frames between the normal IMMINENT threshold and
  // plan_clear_ttc_sec: the TTC itself is the delay (1.7 s -> 1.0 s is about 7
  // frames at 10 Hz), so no separate frame counter is needed. Once the TTC
  // reaches plan_clear_ttc_sec the hit escapes the delay and escalates.
  const bool release_without_delay =
      !(plan_clear_ttc_sec > 0.0) || pred_ttc_sec <= plan_clear_ttc_sec;
  // Both outcomes are hard-gated on plan_enabled: disabled == legacy behaviour.
  const bool defer_escalation =
      plan_enabled && defer_due_to_plan && !release_without_delay;
  const bool cap_severity_at_imminent = plan_enabled && defer_due_to_plan;

  // Platoon-follow low-speed "plan hugs the boundary" suppression.
  //
  // In platoon follow below a crawl speed, closely tracking a valid LEAD, the
  // planning trajectory is generated to follow that LEAD along the road edge. If
  // the plan itself crosses the SAME-side boundary AND the ego is faithfully
  // tracking that plan (small lateral error), the ego's departure is the
  // commanded follow behaviour, not an unintended road exit -- the same shape as
  // the LEAD-crossed untrust. Cap at WARNING so ELKA cannot arm, but keep the
  // HMI alarm.
  //
  // Everything else keeps ELK armed, so this cannot mask a real departure:
  //   - control not in place (|tracking error| over the trust limit) => the plan
  //     is not the path the ego is on, so a crossing is unintended;
  //   - no planning trajectory (plan_available false) => fail-safe, never relax;
  //   - the winning channel is not the lane geometry (freespace / OCC guardrail)
  //     => a hard obstacle, not a platoon follow-edge case;
  //   - not platoon follow, over the speed cap, or not a close valid LEAD.
  const auto& planning = frame.input_snapshot().planning_snapshot;
  const double platoon_ego_speed_mps =
      std::fabs(frame.ego_model().SpeedMpsOr(0.0));
  const double platoon_lead_distance_m =
      planning.front_bumper_distance_m > 0.0 ? planning.front_bumper_distance_m
                                              : planning.leading_vehicle_x;
  const bool platoon_follow_plan_hug =
      config.road_departure_leader_untrust_platoon_enabled &&
      lane_channel_winning && !side.empty() && plan_available && plan_risk &&
      plan_side == side && plan_tracking_trusted &&
      planning.ipts_function_mode == kIptsPlatoonFollowMode &&
      planning.find_valid_leading_vehicle &&
      std::isfinite(planning.leading_vehicle_x) &&
      planning.leading_vehicle_x > 0.0 &&
      platoon_ego_speed_mps <=
          config.road_departure_leader_untrust_platoon_max_speed_mps &&
      platoon_lead_distance_m <=
          config.road_departure_leader_untrust_platoon_max_lead_distance_m;

  result.triggered = true;
  result.code = "PLANNER_ROAD_DEPARTURE";
  result.side = side;
  result.current_body_hit = lane_hit || freespace_hit || guardrail_hit;
  result.exceed_m = exceed_m;
  result.boundary_geometry_untrusted = geometry_untrusted;
  result.platoon_follow_plan_hug = platoon_follow_plan_hug;
  result.plan_clear_deferred = defer_escalation;
  result.cap_severity_at_imminent = cap_severity_at_imminent;
  if (pred_hit && std::isfinite(pred_ttc_sec) && !defer_escalation) {
    result.metric_name = "predicted_road_boundary_exceed_ttc_sec";
    result.metric = pred_ttc_sec;
    result.predicted_ttc_sec = pred_ttc_sec;
  } else if (defer_escalation) {
    // Plan cleared the hit: keep the lateral exceed as the metric so the frame
    // is still explainable, and leave predicted_ttc_sec unset (1e9) so
    // RecordIssue() cannot promote it to IMMINENT/CRITICAL.
    result.metric_name = "plan_clear_deferred_exceed";
    result.metric = exceed_m;
  } else {
    result.metric_name = "road_boundary_exceed";
    result.metric = exceed_m;
  }
  result.metric_unit = "m";
  result.duration_sec = static_cast<double>(consecutive_hit_frames_);
  std::ostringstream stream;
  stream << "planning monitor road departure: side=" << side
         << " source=" << source
         << " exceed_m=" << exceed_m
         << " consecutive_frames=" << consecutive_hit_frames_;
  // Only print the TTC that actually drove the severity. A deferred frame keeps
  // predicted_ttc_sec unset, so echoing the raw value here would make the
  // reason contradict the field and a missed ELKA arming unexplainable.
  if (pred_hit && std::isfinite(pred_ttc_sec) && !defer_escalation) {
    stream << " predicted_ttc_sec=" << pred_ttc_sec;
  }
  if (plan_enabled) {
    stream << " plan_available=" << (plan_available ? 1 : 0)
           << " plan_risk=" << (plan_risk ? 1 : 0)
           << " plan_tracking_ok=" << (plan_tracking_trusted ? 1 : 0)
           << " tracking_error_m=" << primary_driver.tracking_lateral_error_m;
    if (plan_available && plan_risk && std::isfinite(plan_ttc_sec)) {
      stream << " plan_ttc_sec=" << plan_ttc_sec
             << " plan_exceed_m=" << plan_exceed_m;
    }
    if (defer_escalation) {
      stream << " escalate_deferred=plan_safer";
    }
    if (defer_due_to_plan) {
      stream << " severity_capped=imminent";
    }
    if (release_without_delay && defer_due_to_plan) {
      stream << " plan_clear_release_ttc=" << plan_clear_ttc_sec;
    }
  }
  if (geometry_untrusted) {
    const int index = side == "left" ? kBoundarySideLeft : kBoundarySideRight;
    stream << " boundary_geometry_untrusted=1 leader_beyond_m="
           << leader_untrust_.leader_beyond_m[index]
           << " leader_x_m=" << leader_untrust_.leader_x_m;
  }
  if (platoon_follow_plan_hug) {
    stream << " platoon_follow_plan_hug=1 plan_exceed_m=" << plan_exceed_m
           << " plan_ttc_sec=" << plan_ttc_sec
           << " tracking_error_m=" << primary_driver.tracking_lateral_error_m;
  }
  if (corridor_measured && !side.empty()) {
    stream << " corridor_left_room_m=" << corridor_left_room_m
           << " corridor_right_room_m=" << corridor_right_room_m
           << " corridor_suppress="
           << (result.narrow_corridor_no_escape ? 1 : 0);
  }
  result.reason = stream.str();
  if (consecutive_hit_frames_ == required) {
    AINFO << result.reason;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
