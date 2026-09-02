/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/occupancy_collision_query.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

WorldModelTrajectoryPoint OccupancySampleToTrajectoryPoint(
    const EgoPredictedTrajectorySample& sample, bool trailer) {
  WorldModelTrajectoryPoint point;
  point.relative_time = sample.relative_time;
  point.s = sample.path_s;
  if (trailer && sample.trailer_valid) {
    point.x = sample.trailer_axle_x;
    point.y = sample.trailer_axle_y;
    point.theta = sample.trailer_heading;
    point.articulation_angle_rad =
        geom::NormalizeAngle(sample.theta - sample.trailer_heading);
    point.articulation_angle_valid = true;
  } else {
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
  }
  return point;
}

geom::Polygon2D BuildBufferedTractorPolygon(
    const EgoPredictedTrajectorySample& sample,
    const PredictionObstacleCollisionConfig& config, double lateral_buffer_m) {
  return geom::BuildVehicleBoxFromReference(
      {sample.x, sample.y}, sample.theta,
      std::max(0.0, config.ego_front_offset_m),
      std::max(0.0, config.ego_rear_offset_m),
      std::max(0.0, config.ego_half_width_m + lateral_buffer_m));
}

geom::Polygon2D BuildTractorBodyPolygon(
    const EgoPredictedTrajectorySample& sample,
    const PredictionObstacleCollisionConfig& config) {
  return BuildBufferedTractorPolygon(sample, config, 0.0);
}

geom::Polygon2D BuildBufferedTrailerPolygon(
    const EgoPredictedTrajectorySample& sample,
    const TrailerCollisionConfig& config, double lateral_buffer_m) {
  return geom::BuildVehicleBoxFromReference(
      {sample.trailer_axle_x, sample.trailer_axle_y},
      sample.trailer_heading,
      std::max(0.0, config.trailer_front_offset_m),
      std::max(0.0, config.trailer_rear_offset_m),
      std::max(0.0, config.trailer_half_width_m + lateral_buffer_m));
}

geom::Polygon2D BuildTrailerBodyPolygon(
    const EgoPredictedTrajectorySample& sample,
    const TrailerCollisionConfig& config) {
  return BuildBufferedTrailerPolygon(sample, config, 0.0);
}

std::vector<CollisionQueryPolygonSample> BuildOccupancySamples(
    const std::vector<EgoPredictedTrajectorySample>& trajectory_samples,
    bool trailer, bool buffered,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config,
    double lateral_buffer_m) {
  std::vector<CollisionQueryPolygonSample> query_samples;
  query_samples.reserve(trajectory_samples.size());
  for (const auto& occ : trajectory_samples) {
    if (trailer && !occ.trailer_valid) {
      continue;
    }
    CollisionQueryPolygonSample query_sample;
    query_sample.time_begin = occ.relative_time;
    query_sample.time_end = occ.relative_time;
    query_sample.path_s_begin = occ.path_s;
    query_sample.path_s_end = occ.path_s;
    if (trailer) {
      query_sample.polygon =
          buffered
              ? BuildBufferedTrailerPolygon(occ, trailer_config, lateral_buffer_m)
              : occ.trailer_polygon;
    } else {
      query_sample.polygon =
          buffered
              ? BuildBufferedTractorPolygon(occ, tractor_config, lateral_buffer_m)
              : occ.tractor_polygon;
    }
    if (query_sample.polygon.empty()) {
      continue;
    }
    query_samples.emplace_back(std::move(query_sample));
  }
  return query_samples;
}

CollisionQueryVehicleShape BuildTractorShape(
    const PredictionObstacleCollisionConfig& config, const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRACTOR";
  shape.ego_half_width_m = config.ego_half_width_m;
  shape.ego_front_offset_m = config.ego_front_offset_m;
  shape.ego_rear_offset_m = config.ego_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

CollisionQueryVehicleShape BuildTrailerShape(
    const TrailerCollisionConfig& config, const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRAILER";
  shape.ego_half_width_m = config.trailer_half_width_m;
  shape.ego_front_offset_m = config.trailer_front_offset_m;
  shape.ego_rear_offset_m = config.trailer_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

void FillContactDetail(CollisionQueryContact& contact,
                       const EgoPredictedTrajectorySample& sample, bool trailer,
                       const CollisionQueryVehicleShape& shape) {
  if (!contact.valid || contact.clearance_m > geom::kEpsilon) {
    return;
  }
  const geom::Point2D reference =
      trailer ? geom::Point2D{sample.trailer_axle_x, sample.trailer_axle_y}
              : geom::Point2D{sample.x, sample.y};
  const double heading =
      trailer ? sample.trailer_heading : sample.theta;
  contact.contact_detail =
      DescribeCollisionContact(contact.ego_polygon, contact.object_polygon,
                               reference, heading, shape,
                               sample.relative_time, sample.path_s);
  if (trailer) {
    contact.contact_detail.articulation_angle_valid = true;
    contact.contact_detail.articulation_angle_rad =
        geom::NormalizeAngle(sample.theta - sample.trailer_heading);
  }
}

void AccumulateOccupancyResult(
    const CollisionQueryResult& result,
    const std::vector<EgoPredictedTrajectorySample>& samples,
    bool trailer, const CollisionQueryVehicleShape& body_shape,
    const CollisionQueryVehicleShape& buffered_shape,
    const std::string& body_label, const std::string& buffered_label,
    OccupancyPathCollisionClearance* clearance) {
  if (clearance == nullptr) {
    return;
  }
  const auto* body = result.FindShape(body_label);
  const auto* buffered = result.FindShape(buffered_label);
  const double prior_buffered = clearance->buffered_clearance_m;
  if (body != nullptr && body->evaluated) {
    clearance->valid = true;
    clearance->body_clearance_m =
        std::min(clearance->body_clearance_m, body->min_clearance_m);
  }
  if (buffered != nullptr && buffered->evaluated) {
    clearance->valid = true;
    clearance->buffered_clearance_m =
        std::min(clearance->buffered_clearance_m, buffered->min_clearance_m);
  }

  const auto pick_contact = [&](const CollisionQueryShapeResult* shape_result,
                                const CollisionQueryVehicleShape& shape) {
    if (shape_result == nullptr || !shape_result->closest.valid) {
      return;
    }
    CollisionQueryContact contact = shape_result->closest;
    std::size_t best_index = 0;
    double best_dt = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < samples.size(); ++i) {
      const double dt =
          std::fabs(samples[i].relative_time - contact.time_begin);
      if (dt < best_dt) {
        best_dt = dt;
        best_index = i;
      }
    }
    const auto& occ = samples[best_index];
    FillContactDetail(contact, occ, trailer, shape);
    const auto& detail = contact.contact_detail;
    if (detail.valid &&
        (!clearance->contact_detail.valid ||
         detail.time_sec < clearance->contact_detail.time_sec)) {
      clearance->contact_detail = detail;
      clearance->closest_point =
          OccupancySampleToTrajectoryPoint(occ, trailer);
    }
  };

  if (body != nullptr && body->has_overlap) {
    pick_contact(body, body_shape);
    return;
  }
  if (!clearance->contact_detail.valid && buffered != nullptr &&
      buffered->closest.valid &&
      buffered->min_clearance_m <= prior_buffered) {
    pick_contact(buffered, buffered_shape);
  }
}

CollisionQueryResult QueryOccupancyLayer(
    const std::vector<EgoPredictedTrajectorySample>& samples,
    const std::vector<CollisionQueryObject>& objects, bool trailer,
    bool buffered, const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, double lateral_buffer_m,
    const std::string& shape_label, double broad_phase_expansion_m) {
  const auto polygon_samples =
      BuildOccupancySamples(samples, trailer, buffered,
                            tractor_config, trailer_config, lateral_buffer_m);
  auto result =
      QueryPolygonSamplesCollision(polygon_samples, objects, shape_label,
                                   broad_phase_expansion_m, false);
  const CollisionQueryVehicleShape shape =
      trailer ? BuildTrailerShape(trailer_config, shape_label, lateral_buffer_m)
              : BuildTractorShape(tractor_config, shape_label, lateral_buffer_m);
  if (result.shapes.empty()) {
    return result;
  }
  auto& shape_result = result.shapes.front();
  if (shape_result.closest.valid) {
    const double t = shape_result.closest.time_begin;
    for (std::size_t i = 0; i < samples.size(); ++i) {
      if (std::fabs(samples[i].relative_time - t) <= 0.05) {
        const auto& occ = samples[i];
        FillContactDetail(shape_result.closest, occ, trailer, shape);
        break;
      }
    }
  }
  return result;
}

struct PolyBounds {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
  bool valid = false;
};

PolyBounds ComputePolyBounds(const geom::Polygon2D& polygon) {
  PolyBounds bounds;
  if (polygon.empty()) {
    return bounds;
  }
  bounds.min_x = bounds.max_x = polygon.front().x;
  bounds.min_y = bounds.max_y = polygon.front().y;
  for (const auto& point : polygon) {
    bounds.min_x = std::min(bounds.min_x, point.x);
    bounds.max_x = std::max(bounds.max_x, point.x);
    bounds.min_y = std::min(bounds.min_y, point.y);
    bounds.max_y = std::max(bounds.max_y, point.y);
  }
  bounds.valid = true;
  return bounds;
}

bool PolyBoundsOverlap(const PolyBounds& lhs, const PolyBounds& rhs,
                       double expansion_m) {
  if (!lhs.valid || !rhs.valid) {
    return false;
  }
  return !(lhs.max_x + expansion_m < rhs.min_x - expansion_m ||
           rhs.max_x + expansion_m < lhs.min_x - expansion_m ||
           lhs.max_y + expansion_m < rhs.min_y - expansion_m ||
           rhs.max_y + expansion_m < lhs.min_y - expansion_m);
}

PolyBounds ToPolyBounds(const EgoPredictedHorizonBounds& bounds) {
  PolyBounds out;
  if (!bounds.valid) {
    return out;
  }
  out.min_x = bounds.min_x;
  out.max_x = bounds.max_x;
  out.min_y = bounds.min_y;
  out.max_y = bounds.max_y;
  out.valid = true;
  return out;
}

bool HorizonBoundsMayOverlap(const EgoPredictedTrajectory& predicted_path,
                             bool trailer_jointed,
                             const TrailerCollisionConfig& trailer_config,
                             const PolyBounds& obstacle_bounds,
                             double expansion_m) {
  if (!obstacle_bounds.valid) {
    return true;
  }
  bool has_ego_bounds = false;
  if (predicted_path.horizon_tractor_bounds.valid) {
    has_ego_bounds = true;
    if (PolyBoundsOverlap(ToPolyBounds(predicted_path.horizon_tractor_bounds),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  if (trailer_jointed && trailer_config.enabled &&
      predicted_path.horizon_trailer_bounds.valid) {
    has_ego_bounds = true;
    if (PolyBoundsOverlap(ToPolyBounds(predicted_path.horizon_trailer_bounds),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  return !has_ego_bounds;
}

double PolygonClearanceWithBroadPhase(
    const geom::Polygon2D& ego_polygon,
    const geom::Polygon2D& obstacle_polygon, double broad_phase_expansion_m) {
  if (ego_polygon.size() < 3U) {
    return std::numeric_limits<double>::infinity();
  }
  const PolyBounds ego_bounds = ComputePolyBounds(ego_polygon);
  const PolyBounds obstacle_bounds = ComputePolyBounds(obstacle_polygon);
  if (!PolyBoundsOverlap(ego_bounds, obstacle_bounds,
                         broad_phase_expansion_m)) {
    return std::numeric_limits<double>::infinity();
  }
  return geom::DistancePolygonToPolygon(ego_polygon, obstacle_polygon);
}

struct CoarseTimeWindow {
  double t_begin = 0.0;
  double t_end = 0.0;
  std::vector<const EgoPredictedTrajectorySample*> samples;
  const EgoPredictedTrajectorySample* representative = nullptr;
};

bool SameCoarseWindow(const EgoPredictedTrajectorySample& lhs,
                      const EgoPredictedTrajectorySample& rhs) {
  return std::fabs(lhs.coarse_window_t_begin - rhs.coarse_window_t_begin) <=
             geom::kEpsilon &&
         std::fabs(lhs.coarse_window_t_end - rhs.coarse_window_t_end) <=
             geom::kEpsilon;
}

std::vector<CoarseTimeWindow> BuildCoarseTimeWindows(
    const std::vector<const EgoPredictedTrajectorySample*>& samples) {
  std::vector<CoarseTimeWindow> windows;
  windows.reserve(samples.size());
  for (const auto* sample : samples) {
    if (sample == nullptr) {
      continue;
    }
    if (!windows.empty() && SameCoarseWindow(*windows.back().representative,
                                             *sample)) {
      windows.back().samples.push_back(sample);
      continue;
    }
    CoarseTimeWindow window;
    window.t_begin = sample->coarse_window_t_begin;
    window.t_end = sample->coarse_window_t_end;
    window.samples.push_back(sample);
    window.representative = sample;
    windows.emplace_back(std::move(window));
  }
  return windows;
}

void UpdateMinClearance(double clearance_m,
                        OccupancyPathCollisionClearance* result) {
  if (result == nullptr || !std::isfinite(clearance_m)) {
    return;
  }
  result->valid = true;
  result->body_clearance_m = std::min(result->body_clearance_m, clearance_m);
}

void UpdateMinBufferedClearance(double clearance_m,
                                OccupancyPathCollisionClearance* result) {
  if (result == nullptr || !std::isfinite(clearance_m)) {
    return;
  }
  result->valid = true;
  result->buffered_clearance_m =
      std::min(result->buffered_clearance_m, clearance_m);
}

bool RecordBodyOverlap(
    const EgoPredictedTrajectorySample& sample, bool trailer,
    const geom::Polygon2D& ego_polygon,
    const geom::Polygon2D& obstacle_polygon,
    const CollisionQueryVehicleShape& shape,
    OccupancyPathCollisionClearance* result) {
  if (result == nullptr) {
    return false;
  }
  CollisionContactDetail detail = DescribeCollisionContact(
      ego_polygon, obstacle_polygon,
      trailer ? geom::Point2D{sample.trailer_axle_x, sample.trailer_axle_y}
              : geom::Point2D{sample.x, sample.y},
      trailer ? sample.trailer_heading : sample.theta, shape,
      sample.relative_time, sample.path_s);
  if (trailer) {
    detail.articulation_angle_valid = true;
    detail.articulation_angle_rad =
        geom::NormalizeAngle(sample.theta - sample.trailer_heading);
  }
  if (!detail.valid) {
    return false;
  }
  if (!result->contact_detail.valid ||
      detail.time_sec < result->contact_detail.time_sec) {
    result->contact_detail = detail;
    result->closest_point = OccupancySampleToTrajectoryPoint(sample, trailer);
  }
  return true;
}

void RefineWindowSamples(
    const CoarseTimeWindow& window, const geom::Polygon2D& obstacle_polygon,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    double broad_phase_expansion_m,
    const CollisionQueryVehicleShape& tractor_body_shape,
    const CollisionQueryVehicleShape& trailer_body_shape,
    OccupancyPathCollisionClearance* result) {
  if (result == nullptr) {
    return;
  }
  for (const auto* sample : window.samples) {
    if (sample == nullptr) {
      continue;
    }
    if (result->contact_detail.valid &&
        sample->relative_time >
            result->contact_detail.time_sec + geom::kEpsilon) {
      break;
    }

    const geom::Polygon2D tractor_body_polygon =
        BuildTractorBodyPolygon(*sample, tractor_config);
    const double tractor_body_clearance = PolygonClearanceWithBroadPhase(
        tractor_body_polygon, obstacle_polygon, broad_phase_expansion_m);
    UpdateMinClearance(tractor_body_clearance, result);
    const geom::Polygon2D buffered_tractor = BuildBufferedTractorPolygon(
        *sample, tractor_config, tractor_config.lateral_buffer_m);
    UpdateMinBufferedClearance(
        PolygonClearanceWithBroadPhase(buffered_tractor, obstacle_polygon,
                                       broad_phase_expansion_m),
        result);
    if (tractor_body_clearance <= geom::kEpsilon) {
      RecordBodyOverlap(*sample, false, tractor_body_polygon,
                        obstacle_polygon, tractor_body_shape, result);
      return;
    }

    if (trailer_jointed && trailer_config.enabled && sample->trailer_valid) {
      const geom::Polygon2D trailer_body_polygon =
          BuildTrailerBodyPolygon(*sample, trailer_config);
      const double trailer_body_clearance = PolygonClearanceWithBroadPhase(
          trailer_body_polygon, obstacle_polygon, broad_phase_expansion_m);
      UpdateMinClearance(trailer_body_clearance, result);
      const geom::Polygon2D buffered_trailer = BuildBufferedTrailerPolygon(
          *sample, trailer_config, tractor_config.lateral_buffer_m);
      UpdateMinBufferedClearance(
          PolygonClearanceWithBroadPhase(buffered_trailer, obstacle_polygon,
                                         broad_phase_expansion_m),
          result);
      if (trailer_body_clearance <= geom::kEpsilon) {
        RecordBodyOverlap(*sample, true, trailer_body_polygon,
                          obstacle_polygon, trailer_body_shape, result);
        return;
      }
    }
  }
}

}  // namespace

OccupancyPathCollisionClearance QueryOccupancyPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const std::vector<CollisionQueryObject>& objects,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    double broad_phase_expansion_m) {
  OccupancyPathCollisionClearance clearance;
  if (!predicted_path.HasTimeTrajectory() || objects.empty()) {
    return clearance;
  }
  const auto& samples = predicted_path.trajectory_samples;
  const CollisionQueryVehicleShape tractor_body_shape =
      BuildTractorShape(tractor_config, "body", 0.0);
  const CollisionQueryVehicleShape tractor_buffered_shape =
      BuildTractorShape(tractor_config, "buffered",
                        tractor_config.lateral_buffer_m);
  AccumulateOccupancyResult(
      QueryOccupancyLayer(samples, objects, false, false,
                          tractor_config, trailer_config, 0.0, "body",
                          broad_phase_expansion_m),
      samples, false, tractor_body_shape, tractor_buffered_shape,
      "body", "buffered", &clearance);
  AccumulateOccupancyResult(
      QueryOccupancyLayer(samples, objects, false, true,
                          tractor_config, trailer_config,
                          tractor_config.lateral_buffer_m, "buffered",
                          broad_phase_expansion_m),
      samples, false, tractor_body_shape, tractor_buffered_shape,
      "body", "buffered", &clearance);

  if (trailer_jointed && trailer_config.enabled) {
    const CollisionQueryVehicleShape trailer_body_shape =
        BuildTrailerShape(trailer_config, "trailer_body", 0.0);
    const CollisionQueryVehicleShape trailer_buffered_shape =
        BuildTrailerShape(trailer_config, "trailer_buffered",
                          tractor_config.lateral_buffer_m);
    AccumulateOccupancyResult(
        QueryOccupancyLayer(samples, objects, true, false,
                            tractor_config, trailer_config, 0.0,
                            "trailer_body", broad_phase_expansion_m),
        samples, true, trailer_body_shape, trailer_buffered_shape,
        "trailer_body", "trailer_buffered", &clearance);
    AccumulateOccupancyResult(
        QueryOccupancyLayer(samples, objects, true, true,
                            tractor_config, trailer_config,
                            tractor_config.lateral_buffer_m, "trailer_buffered",
                            broad_phase_expansion_m),
        samples, true, trailer_body_shape, trailer_buffered_shape,
        "trailer_body", "trailer_buffered", &clearance);
  }
  return clearance;
}

OccupancyPathCollisionClearance QueryStaticPredictionPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const std::vector<CollisionQueryObject>& objects,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    double horizon_sec, double broad_phase_expansion_m) {
  OccupancyPathCollisionClearance result;
  if (!predicted_path.HasTimeTrajectory() || objects.empty()) {
    return result;
  }
  const geom::Polygon2D& obstacle_polygon = objects.front().polygon;
  if (obstacle_polygon.size() < 3U) {
    return result;
  }
  const PolyBounds obstacle_bounds = ComputePolyBounds(obstacle_polygon);
  if (!HorizonBoundsMayOverlap(predicted_path, trailer_jointed, trailer_config,
                               obstacle_bounds, broad_phase_expansion_m)) {
    result.decision_stage = collision_decision_stage::kCoarseAabb;
    return result;
  }

  std::vector<const EgoPredictedTrajectorySample*> horizon_samples;
  horizon_samples.reserve(predicted_path.trajectory_samples.size());
  for (const auto& sample : predicted_path.trajectory_samples) {
    if (sample.relative_time <= horizon_sec + geom::kEpsilon) {
      horizon_samples.push_back(&sample);
    }
  }
  if (horizon_samples.empty()) {
    result.decision_stage = collision_decision_stage::kCoarseAabb;
    return result;
  }

  const CollisionQueryVehicleShape tractor_body_shape =
      BuildTractorShape(tractor_config, "body", 0.0);
  const CollisionQueryVehicleShape trailer_body_shape =
      BuildTrailerShape(trailer_config, "trailer_body", 0.0);

  bool entered_precise = false;
  bool any_window = false;
  const auto windows = BuildCoarseTimeWindows(horizon_samples);
  for (const auto& window : windows) {
    if (window.representative == nullptr || window.samples.empty()) {
      continue;
    }
    any_window = true;
    const auto& rep = *window.representative;
    const bool coarse_ready = rep.coarse_envelope_valid;
    double coarse_body_clearance =
        std::numeric_limits<double>::infinity();
    if (coarse_ready && rep.tractor_coarse_envelope.size() >= 3U) {
      coarse_body_clearance =
          PolygonClearanceWithBroadPhase(rep.tractor_coarse_envelope,
                                         obstacle_polygon,
                                         broad_phase_expansion_m);
    }
    if (trailer_jointed && trailer_config.enabled && rep.trailer_valid &&
        coarse_ready && rep.trailer_coarse_envelope.size() >= 3U) {
      coarse_body_clearance = std::min(
          coarse_body_clearance,
          PolygonClearanceWithBroadPhase(rep.trailer_coarse_envelope,
                                         obstacle_polygon,
                                         broad_phase_expansion_m));
    }

    if (!coarse_ready) {
      entered_precise = true;
      RefineWindowSamples(window, obstacle_polygon, tractor_config,
                          trailer_config, trailer_jointed,
                          broad_phase_expansion_m, tractor_body_shape,
                          trailer_body_shape, &result);
      if (result.contact_detail.valid) {
        result.decision_stage = collision_decision_stage::kPrecise;
        return result;
      }
      continue;
    }

    if (coarse_ready &&
        coarse_body_clearance > broad_phase_expansion_m) {
      continue;
    }

    entered_precise = true;
    RefineWindowSamples(window, obstacle_polygon, tractor_config,
                        trailer_config, trailer_jointed,
                        broad_phase_expansion_m, tractor_body_shape,
                        trailer_body_shape, &result);
    if (result.contact_detail.valid) {
      result.decision_stage = collision_decision_stage::kPrecise;
      return result;
    }
  }
  if (entered_precise) {
    result.decision_stage = collision_decision_stage::kPrecise;
  } else if (any_window) {
    result.decision_stage = collision_decision_stage::kCoarseWindow;
  } else {
    result.decision_stage = collision_decision_stage::kCoarseAabb;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
