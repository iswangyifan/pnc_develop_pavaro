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
                       double* y_at_x) {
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
    } else if (side < 0 && y > best_y) {
      found = true;
      best_y = y;
    }
  }
  if (!found) {
    return false;
  }
  *y_at_x = best_y;
  return true;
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
                       double* y_at_x) {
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
      } else if (side < 0 && y > best_y) {
        found = true;
        best_y = y;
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

void PlannerRoadDepartureCheck::Reset() { consecutive_hit_frames_ = 0; }

bool PlannerRoadDepartureCheck::EvaluateLaneBoundary(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, std::string* side, double* exceed_m) const {
  const auto& world_model = frame.world_model();
  if (!world_model.HasLaneLines()) {
    return false;
  }
  const double margin = config.road_departure_margin_m;
  const LateralDir lateral_dir = DetermineLateralDir(frame);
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
      if (FindLaneBoundaryY(world_model, vertex.x, config, 1, &left_y) &&
          vertex.y >= left_y - margin) {
        if (side != nullptr) {
          *side = "left";
        }
        if (exceed_m != nullptr) {
          *exceed_m = vertex.y - left_y;
        }
        return true;
      }
    }
    if (allow_right) {
      double right_y = 0.0;
      if (FindLaneBoundaryY(world_model, vertex.x, config, -1, &right_y) &&
          vertex.y <= right_y + margin) {
        if (side != nullptr) {
          *side = "right";
        }
        if (exceed_m != nullptr) {
          *exceed_m = right_y - vertex.y;
        }
        return true;
      }
    }
  }
  return false;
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
    double ego_half_width_m, std::string* side, double* exceed_m) const {
  const auto& world_model = frame.world_model();
  if (!world_model.HasProcessedOccPolygons()) {
    return false;
  }
  const double margin = config.road_departure_occ_guardrail_margin_m;
  const LateralDir lateral_dir = DetermineLateralDir(frame);
  for (const auto& vertex : CollectEgoEdges(frame, ego_half_width_m)) {
    const bool allow_left =
        !vertex.from_trailer || lateral_dir == LateralDir::kLeft;
    const bool allow_right =
        !vertex.from_trailer || lateral_dir == LateralDir::kRight;

    if (allow_left) {
      double left_y = 0.0;
      if (FindOccGuardrailY(world_model, vertex.x, config, 1, &left_y) &&
          vertex.y >= left_y - margin) {
        if (side != nullptr) {
          *side = "left";
        }
        if (exceed_m != nullptr) {
          *exceed_m = vertex.y - left_y;
        }
        return true;
      }
    }
    if (allow_right) {
      double right_y = 0.0;
      if (FindOccGuardrailY(world_model, vertex.x, config, -1, &right_y) &&
          vertex.y <= right_y + margin) {
        if (side != nullptr) {
          *side = "right";
        }
        if (exceed_m != nullptr) {
          *exceed_m = right_y - vertex.y;
        }
        return true;
      }
    }
  }
  return false;
}

bool PlannerRoadDepartureCheck::EvaluatePredictedDeparture(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m, std::string* side, double* exceed_m,
    double* ttc_sec, std::string* source) const {
  const auto& ego = frame.ego_model();
  if (!ego.HasYawRatePredictedTrajectory()) {
    return false;
  }
  const auto& yaw_rate = ego.YawRatePredictedTrajectory();
  if (!yaw_rate.HasTimeTrajectory()) {
    return false;
  }
  const auto& world_model = frame.world_model();
  const double lane_margin = config.road_departure_margin_m;
  const double guardrail_margin = config.road_departure_occ_guardrail_margin_m;
  // The predicted (ELKA) channel drives the same future body corners against
  // physical road boundaries by default. OCC guardrail (type=3/sub_type=28)
  // polylines are noisy and can falsely trip ELKA, so they are opt-in here.
  const bool occ_guardrail_enabled =
      config.road_departure_predicted_occ_guardrail_enabled;
  const LateralDir lateral_dir = DetermineLateralDir(frame);

  double earliest_ttc = std::numeric_limits<double>::infinity();
  std::string hit_side;
  std::string hit_source;
  double hit_exceed = 0.0;

  // Test one future body corner against the physical road boundaries.
  // Physical lane boundaries (ROAD_BOUNDARY / CURB / GUARDRAIL lane lines)
  // are always used; OCC guardrail polylines are only used when
  // road_departure_predicted_occ_guardrail_enabled is set. Freespace is
  // intentionally NOT consulted. Trailer corners only count on the side
  // matching the current lateral movement direction (same rule as the
  // real-time checks).
  const auto consider_corner = [&](const geom::Point2D& corner,
                                   bool from_trailer, double time_sec) {
    if (time_sec >= earliest_ttc) {
      return;  // an earlier hit already dominates
    }
    const bool allow_left =
        !from_trailer || lateral_dir == LateralDir::kLeft;
    const bool allow_right =
        !from_trailer || lateral_dir == LateralDir::kRight;
    if (allow_left) {
      double left_y = 0.0;
      if (FindLaneBoundaryY(world_model, corner.x, config, 1, &left_y) &&
          corner.y >= left_y - lane_margin) {
        earliest_ttc = time_sec;
        hit_side = "left";
        hit_source = "predicted_lane_boundary";
        hit_exceed = corner.y - left_y;
        return;
      }
    }
    if (allow_right) {
      double right_y = 0.0;
      if (FindLaneBoundaryY(world_model, corner.x, config, -1, &right_y) &&
          corner.y <= right_y + lane_margin) {
        earliest_ttc = time_sec;
        hit_side = "right";
        hit_source = "predicted_lane_boundary";
        hit_exceed = right_y - corner.y;
        return;
      }
    }
    if (occ_guardrail_enabled && allow_left) {
      double left_y = 0.0;
      if (FindOccGuardrailY(world_model, corner.x, config, 1, &left_y) &&
          corner.y >= left_y - guardrail_margin) {
        earliest_ttc = time_sec;
        hit_side = "left";
        hit_source = "predicted_occ_guardrail";
        hit_exceed = corner.y - left_y;
        return;
      }
    }
    if (occ_guardrail_enabled && allow_right) {
      double right_y = 0.0;
      if (FindOccGuardrailY(world_model, corner.x, config, -1, &right_y) &&
          corner.y <= right_y + guardrail_margin) {
        earliest_ttc = time_sec;
        hit_side = "right";
        hit_source = "predicted_occ_guardrail";
        hit_exceed = right_y - corner.y;
        return;
      }
    }
  };

  for (const auto& sample : yaw_rate.trajectory_samples) {
    if (!std::isfinite(sample.relative_time) || sample.relative_time <= 0.0) {
      continue;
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
        consider_corner(corner, false, sample.relative_time);
      }
      if (sample.trailer_valid && !sample.trailer_polygon.empty()) {
        for (const auto& corner : sample.trailer_polygon) {
          if (!geom::IsFinitePoint(corner)) {
            continue;
          }
          consider_corner(corner, true, sample.relative_time);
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
                      false, sample.relative_time);
      consider_corner(geom::Point2D{sample.x - half_width * nx,
                                    sample.y - half_width * ny},
                      false, sample.relative_time);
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

PlanningMonitorCheckResult PlannerRoadDepartureCheck::Check(
    const Frame& frame, const PlanningMonitorConfig& config,
    double ego_half_width_m) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_road_departure";
  if (!config.road_departure_enabled) {
    consecutive_hit_frames_ = 0;
    return result;
  }

  std::string side;
  double exceed_m = 0.0;
  const bool lane_hit =
      EvaluateLaneBoundary(frame, config, ego_half_width_m, &side, &exceed_m);
  std::string freespace_side;
  double freespace_exceed_m = 0.0;
  const bool freespace_hit = EvaluateFreespace(
      frame, config, ego_half_width_m, &freespace_side, &freespace_exceed_m);
  std::string guardrail_side;
  double guardrail_exceed_m = 0.0;
  const bool guardrail_hit = EvaluateOccGuardrail(
      frame, config, ego_half_width_m, &guardrail_side, &guardrail_exceed_m);

  // ── Prediction-based road departure check ──
  // Uses the yaw-rate predicted trajectory (future body corners) to detect
  // future departures against physical lane boundaries (ROAD_BOUNDARY /
  // CURB / GUARDRAIL) and OCC guardrail polylines before the vehicle
  // physically reaches the edge. Freespace is intentionally NOT used for
  // prediction (only the real-time freespace check above uses it).
  std::string pred_side;
  double pred_exceed_m = 0.0;
  double pred_ttc_sec = 1.0e9;
  std::string pred_source;
  const bool pred_hit = EvaluatePredictedDeparture(
      frame, config, ego_half_width_m, &pred_side, &pred_exceed_m,
      &pred_ttc_sec, &pred_source);

  const bool raw_hit = lane_hit || freespace_hit || guardrail_hit || pred_hit;
  if (!lane_hit && freespace_hit) {
    side = freespace_side;
    exceed_m = freespace_exceed_m;
  } else if (!lane_hit && !freespace_hit && guardrail_hit) {
    side = guardrail_side;
    exceed_m = guardrail_exceed_m;
  } else if (!lane_hit && !freespace_hit && !guardrail_hit && pred_hit) {
    // Prediction-only hit: use prediction result (future departure).
    side = pred_side;
    exceed_m = pred_exceed_m;
  }
  const char* source = "lane_boundary";
  if (!lane_hit && freespace_hit) {
    source = "freespace";
  } else if (!lane_hit && guardrail_hit) {
    source = "occ_guardrail";
  } else if (!lane_hit && !freespace_hit && !guardrail_hit && pred_hit) {
    source = pred_source.c_str();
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

  result.triggered = true;
  result.code = "PLANNER_ROAD_DEPARTURE";
  result.side = side;
  if (pred_hit && std::isfinite(pred_ttc_sec)) {
    result.metric_name = "predicted_road_boundary_exceed_ttc_sec";
    result.metric = pred_ttc_sec;
    result.predicted_ttc_sec = pred_ttc_sec;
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
  if (pred_hit && std::isfinite(pred_ttc_sec)) {
    stream << " predicted_ttc_sec=" << pred_ttc_sec;
  }
  result.reason = stream.str();
  if (consecutive_hit_frames_ == required) {
    AINFO << result.reason;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
