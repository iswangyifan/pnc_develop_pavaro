/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/processing/prediction_obstacle_process_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kMinimumObstacleDimensionM = 1.0e-3;
constexpr double kDefaultStaticSpeedThresholdMps = 0.2;
constexpr double kDefaultStaticDisplacementThresholdM = 0.5;
// PerceptionObstacle.fusion_state bitmask: 1=fuod, 2=radar, 4=lod, 8=occ,
// 16=v2v, 32=camera. Equality to 2 means radar is the only associated sensor.
// 0 is unset / reserve fusion (no sensor bit).
// Exact 8 (OCC only) / 10 (OCC|radar) are consumed as OCC polygons via
// WorldModelTask::AppendOccPolygonsFromPrediction (see
// IsPredictionOccConsumedFusionState).
constexpr int32_t kRadarOnlyFusionState = 2;
constexpr int32_t kUnsetFusionState = 0;
// EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标.
constexpr uint32_t kPrimaryDebugObstacle = 1;
constexpr double kTtcGateEps = 1.0e-6;
constexpr double kDegToRad = M_PI / 180.0;
// A vehicle already inside the lane keeps its flag until it clears the
// geometric overlap boundary by this additional lateral distance.
constexpr double kEgoLaneExitHysteresisM = 0.30;
// Keep a track's hysteresis state briefly across missed prediction frames.
constexpr uint64_t kEgoLaneMembershipRetentionFrames = 3;

const char* ObstacleTypeName(WorldModelObstacle::ObstacleType type) {
  switch (type) {
    case WorldModelObstacle::ObstacleType::PEDESTRIAN:
      return "PEDESTRIAN";
    case WorldModelObstacle::ObstacleType::BICYCLE:
      return "BICYCLE";
    case WorldModelObstacle::ObstacleType::VEHICLE:
      return "VEHICLE";
    default:
      return "OTHER";
  }
}

const char* Yn(bool value) { return value ? "Y" : "N"; }

bool IsForwardVehicleInEgoLane(const EgoState& ego,
                               const std::vector<WorldModelTrajectoryPoint>& centerline,
                               double lane_width_m,
                               const WorldModelObstacle& obstacle,
                               bool was_in_ego_lane) {
  if (!ego.valid || obstacle.type != WorldModelObstacle::ObstacleType::VEHICLE ||
      obstacle.is_virtual || centerline.size() < 2U ||
      !std::isfinite(lane_width_m) || lane_width_m <= 0.0) {
    return false;
  }
  const double dx = obstacle.x - ego.loc_x;
  const double dy = obstacle.y - ego.loc_y;
  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const double obs_x = dx * cos_h + dy * sin_h;
  const double obs_y = -dx * sin_h + dy * cos_h;
  const double heading = geometry::NormalizeAngle(obstacle.heading - ego.loc_heading);
  const double obstacle_half_width =
      0.5 * (std::abs(obstacle.length * std::sin(heading)) +
             std::abs(obstacle.width * std::cos(heading)));
  double best_distance_sq = std::numeric_limits<double>::infinity();
  double best_s = 0.0;
  double best_l = 0.0;
  for (std::size_t i = 1; i < centerline.size(); ++i) {
    const auto& a = centerline[i - 1];
    const auto& b = centerline[i];
    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double length_sq = vx * vx + vy * vy;
    if (length_sq <= 1.0e-8) continue;
    const double ratio = std::clamp(((obs_x - a.x) * vx + (obs_y - a.y) * vy) /
                                        length_sq,
                                    0.0, 1.0);
    const double px = a.x + ratio * vx;
    const double py = a.y + ratio * vy;
    const double ex = obs_x - px;
    const double ey = obs_y - py;
    const double distance_sq = ex * ex + ey * ey;
    if (distance_sq >= best_distance_sq) continue;
    const double segment_heading = std::atan2(vy, vx);
    best_distance_sq = distance_sq;
    best_s = a.s + ratio * (b.s - a.s);
    best_l = -std::sin(segment_heading) * ex + std::cos(segment_heading) * ey;
  }
  const double longitudinal_half_extent =
      0.5 * (std::abs(obstacle.length * std::cos(heading)) +
             std::abs(obstacle.width * std::sin(heading)));
  const double lateral_limit_m =
      0.5 * lane_width_m + obstacle_half_width +
      (was_in_ego_lane ? kEgoLaneExitHysteresisM : 0.0);
  return best_s > 0.0 && best_s + longitudinal_half_extent > 0.0 &&
         std::abs(best_l) <= lateral_limit_m;
}

double EgoLaneWidthM(const Frame& frame) {
  constexpr double kDefaultLaneWidthM = 3.75;
  const auto& ego_model = frame.ego_model();
  if (!ego_model.HasEgoLaneId()) return kDefaultLaneWidthM;
  for (const auto& lane : frame.input_snapshot().em_lane_snapshot.lane_info()) {
    if (lane.has_lane_id() && lane.lane_id() == ego_model.EgoLaneId() &&
        lane.has_width() && std::isfinite(lane.width()) && lane.width() > 0.0) {
      return lane.width();
    }
  }
  return kDefaultLaneWidthM;
}

double ObstacleLongitudinalHalfExtent(double heading_rel_rad, double length,
                                      double width) {
  const double half_l = std::max(0.0, length) * 0.5;
  const double half_w = std::max(0.0, width) * 0.5;
  return std::abs(half_l * std::cos(heading_rel_rad)) +
         std::abs(half_w * std::sin(heading_rel_rad));
}

const char* TtcSkipReason(bool in_front_corridor, double gap_m,
                          double obs_ego_y, double lat_gate_m,
                          double closing_speed) {
  if (!in_front_corridor) {
    if (!(gap_m > kTtcGateEps)) {
      return "gap<=0";
    }
    if (std::abs(obs_ego_y) > lat_gate_m) {
      return "lat_gate";
    }
    return "not_front";
  }
  if (closing_speed <= kTtcGateEps) {
    return "not_closing";
  }
  return "computed";
}

void LogProcessedObstacle(uint64_t sequence_num, const EgoState& ego,
                          const PredictionObstacleEnrichmentOptions& options,
                          const WorldModelObstacle& obstacle) {
  const double dx = obstacle.x - ego.loc_x;
  const double dy = obstacle.y - ego.loc_y;
  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const double obs_ego_x = dx * cos_h + dy * sin_h;
  const double obs_ego_y = -dx * sin_h + dy * cos_h;
  const double heading_rel =
      geometry::NormalizeAngle(obstacle.heading - ego.loc_heading);
  const double heading_diff_deg = std::fabs(heading_rel) / kDegToRad;
  const double half_extent = ObstacleLongitudinalHalfExtent(
      heading_rel, obstacle.length, obstacle.width);
  const double gap_m =
      obs_ego_x - std::max(0.0, options.ego_front_offset_m) - half_extent;
  const double lat_gate_m = std::max(options.ego_half_width_m,
                                     options.longitudinal_risk_lat_gate_m);
  const bool in_front_corridor =
      gap_m > kTtcGateEps && std::abs(obs_ego_y) <= lat_gate_m;
  const double closing_speed = -obstacle.vel_x_rel;

  ADEBUG << "processed obs seq=" << sequence_num << " id=" << obstacle.id
        << " type=" << ObstacleTypeName(obstacle.type)
        << " corridor=" << Yn(obstacle.region.front_driving_area)
        << " cross_L=" << Yn(obstacle.region.left_crossing_area)
        << " cross_R=" << Yn(obstacle.region.right_crossing_area)
        << " ego_xy=(" << obs_ego_x << "," << obs_ego_y << ")"
        << " gap=" << gap_m << " lat_gate=" << lat_gate_m
        << " in_ttc_gate=" << Yn(in_front_corridor)
        << " ttc_reason=" << TtcSkipReason(in_front_corridor, gap_m, obs_ego_y,
                                           lat_gate_m, closing_speed)
        << " ttc=" << obstacle.ttc_sec << " thw=" << obstacle.thw_sec
        << " s=" << obstacle.sl_coordinate.SL_s
        << " l=" << obstacle.sl_coordinate.SL_l
        << " vel_x_rel=" << obstacle.vel_x_rel
        << " closing=" << closing_speed
        << " vx=" << obstacle.vx << " vy=" << obstacle.vy
        << " src=" << obstacle.velocity_source
        << " native=(" << obstacle.native_vx << "," << obstacle.native_vy << ")"
        << " kalman=(" << obstacle.kalman_vx << "," << obstacle.kalman_vy << ")"
        << " fitted=(" << obstacle.fitted_vx << "," << obstacle.fitted_vy << ")"
        << " has_fit=" << Yn(obstacle.has_fitted_velocity)
        << " heading=" << obstacle.heading << " hdiff=" << heading_diff_deg
        << " ax=" << obstacle.ax << " ay=" << obstacle.ay
        << " lw=(" << obstacle.length << "," << obstacle.width << ")"
        << " has_acc=" << Yn(obstacle.has_acceleration);
}

bool IsValidDimension(double value) {
  return std::isfinite(value) && value > kMinimumObstacleDimensionM;
}

bool ShouldDropRadarOnly(bool drop_radar_only,
                         const WorldModelObstacle& obstacle) {
  const bool radar_or_unset =
      obstacle.fusion_state == kRadarOnlyFusionState ||
      obstacle.fusion_state == kUnsetFusionState;
  return drop_radar_only && radar_or_unset &&
         obstacle.is_debug_obstacle != kPrimaryDebugObstacle;
}

void AppendInvalidDimensionIssue(const WorldModelObstacle& obstacle,
                                 const char* code_suffix,
                                 const char* dimension_name,
                                 double value,
                                 WorldModel* world_model) {
  world_model->issues.emplace_back(ModelIssue{
      std::string("PREDICTION_OBSTACLE_") + code_suffix + "_INVALID",
      std::string("prediction obstacle has invalid ") + dimension_name,
      std::to_string(obstacle.id), dimension_name, value, "m", 0.0});
}

PredictionObstacleEnrichmentOptions MakeEnrichmentOptions(
    const SafetyGuardianConfig& config) {
  PredictionObstacleEnrichmentOptions options;
  options.ego_front_offset_m = config.ego_geometry.ego_front_offset_m;
  options.ego_half_width_m = config.ego_geometry.ego_half_width_m;
  options.crossing_min_lat_closing_mps =
      config.prediction_obstacle_processing.crossing_min_lat_closing_mps;
  options.ttc_safety_margin_m =
      config.prediction_obstacle_processing.ttc_safety_margin_m;
  const auto& processing = config.prediction_obstacle_processing;
  options.kinematic_min_dt_sec = processing.kinematic_min_dt_sec;
  options.kinematic_max_dt_sec = processing.kinematic_max_dt_sec;
  options.kinematic_lon_jerk_std = processing.kinematic_lon_jerk_std;
  options.kinematic_lat_jerk_std = processing.kinematic_lat_jerk_std;
  options.kinematic_lon_pos_std_m = processing.kinematic_lon_pos_std_m;
  options.kinematic_lat_pos_std_m = processing.kinematic_lat_pos_std_m;
  options.kinematic_lon_vel_std_mps = processing.kinematic_lon_vel_std_mps;
  options.kinematic_lat_vel_std_mps = processing.kinematic_lat_vel_std_mps;
  options.kinematic_lon_vel_gate_mps = processing.kinematic_lon_vel_gate_mps;
  options.kinematic_lat_vel_gate_mps = processing.kinematic_lat_vel_gate_mps;
  options.kinematic_lon_accel_limit_mps2 =
      processing.kinematic_lon_accel_limit_mps2;
  options.kinematic_lat_accel_limit_mps2 =
      processing.kinematic_lat_accel_limit_mps2;
  options.kinematic_zero_ay_abs_l_m = processing.kinematic_zero_ay_abs_l_m;
  options.velocity_source =
      config.prediction_obstacle_collision.obstacle_velocity_source;
  options.history_window_sec = processing.history_window_sec;
  options.fitted_min_points = processing.fitted_min_points;
  options.fitted_min_dt_sec = processing.fitted_min_dt_sec;
  options.fitted_min_displacement_m = processing.fitted_min_displacement_m;
  return options;
}

void ClassifyProcessedObstacles(WorldModel* world_model,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m) {
  if (world_model == nullptr) {
    return;
  }
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    obstacle.is_static = IsStaticPredictionObstacle(
        obstacle, static_speed_threshold_mps,
        static_displacement_threshold_m);
  }
}

}  // namespace

PredictionObstacleProcessTask::PredictionObstacleProcessTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleProcessTask";
}

bool PredictionObstacleProcessTask::Init() { return true; }

void PredictionObstacleProcessTask::Reset() {
  accel_filters_.clear();
  sl_warm_starts_.clear();
  ego_lane_membership_.clear();
  histories_.clear();
}

void PredictionObstacleProcessTask::PruneEgoLaneMembership(
    uint64_t sequence_num) {
  for (auto it = ego_lane_membership_.begin();
       it != ego_lane_membership_.end();) {
    const uint64_t last_seen = it->second.last_seen_sequence_num;
    if (sequence_num > last_seen &&
        sequence_num - last_seen > kEgoLaneMembershipRetentionFrames) {
      it = ego_lane_membership_.erase(it);
    } else {
      ++it;
    }
  }
}

bool PredictionObstacleProcessTask::Execute(Frame* frame,
                                            GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.clear();
  world_model->has_processed_prediction_obstacles = false;
  if (!world_model->HasPredictionObstacles()) {
    accel_filters_.clear();
    sl_warm_starts_.clear();
    histories_.clear();
    PruneEgoLaneMembership(frame->sequence_num());
    return true;
  }

  double static_speed_threshold_mps = kDefaultStaticSpeedThresholdMps;
  double static_displacement_threshold_m = kDefaultStaticDisplacementThresholdM;
  bool drop_radar_only = true;
  PredictionObstacleEnrichmentOptions enrichment_options;
  const SafetyGuardianConfig* config = nullptr;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = &injector_->internal()->config();
    const auto& processing_config = config->prediction_obstacle_processing;
    static_speed_threshold_mps = processing_config.static_speed_threshold_mps;
    static_displacement_threshold_m =
        processing_config.static_prediction_displacement_threshold_m;
    drop_radar_only = processing_config.drop_radar_only;
    enrichment_options = MakeEnrichmentOptions(*config);
  }

  world_model->processed_prediction_obstacles.reserve(
      world_model->prediction_obstacles.size());
  for (const auto& obstacle : world_model->prediction_obstacles) {
    const bool valid_length = IsValidDimension(obstacle.length);
    const bool valid_width = IsValidDimension(obstacle.width);
    if (!valid_length) {
      AppendInvalidDimensionIssue(obstacle, "LENGTH", "length",
                                  obstacle.length, world_model);
    }
    if (!valid_width) {
      AppendInvalidDimensionIssue(obstacle, "WIDTH", "width", obstacle.width,
                                  world_model);
    }
    if (!valid_length || !valid_width) {
      continue;
    }
    if (IsPredictionOccConsumedFusionState(obstacle.fusion_state)) {
      ADEBUG << "processed obs skip occ_consumed id=" << obstacle.id
             << " fusion_state=" << obstacle.fusion_state;
      continue;
    }
    if (IsLeadVehicleMessageSource(obstacle.message_source)) {
      ADEBUG << "processed obs skip lead_message_source id=" << obstacle.id
             << " message_source=" << obstacle.message_source;
      continue;
    }
    if (ShouldDropRadarOnly(drop_radar_only, obstacle)) {
      ADEBUG << "processed obs skip radar_or_unset id=" << obstacle.id
             << " fusion_state=" << obstacle.fusion_state
             << " is_debug_obstacle=" << obstacle.is_debug_obstacle;
      continue;
    }

    world_model->processed_prediction_obstacles.emplace_back(obstacle);
  }

  world_model->has_processed_prediction_obstacles =
      !world_model->processed_prediction_obstacles.empty();
  if (!world_model->has_processed_prediction_obstacles) {
    accel_filters_.clear();
    sl_warm_starts_.clear();
    histories_.clear();
    PruneEgoLaneMembership(frame->sequence_num());
    return true;
  }

  if (frame->ego_model().HasState() && frame->ego_model().State().valid) {
    const EgoState& ego = frame->ego_model().State();
    const auto predicted_path =
        frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
    const auto frenet_path = BuildEgoFrenetReferencePath(
        ego, world_model->QueryEgoHistoryPath(), predicted_path);
    const EgoRegionMap* region_map =
        world_model->HasEgoRegionMap() ? &world_model->QueryEgoRegionMap()
                                       : nullptr;
    const double ego_speed_mps = frame->ego_model().SpeedMpsOr(ego.speed_mps);
    const double timestamp_sec = frame->timestamp_sec();
    const auto& ego_model = frame->ego_model();
    const auto& lane_centerline = ego_model.EgoLaneCenterlineTrajectory();
    const double lane_width_m = EgoLaneWidthM(*frame);
    const bool has_ego_lane = ego_model.HasEgoLaneId() &&
                              lane_centerline.size() >= 2U;
    if (!has_ego_lane) {
      // Do not carry a positive classification across a lane-data outage.
      ego_lane_membership_.clear();
    }
    for (auto& obstacle : world_model->processed_prediction_obstacles) {
      if (has_ego_lane) {
        auto& membership = ego_lane_membership_[obstacle.id];
        const bool was_in_ego_lane =
            membership.is_in_ego_lane &&
            membership.lane_id == ego_model.EgoLaneId();
        obstacle.is_in_ego_lane = IsForwardVehicleInEgoLane(
            ego, lane_centerline, lane_width_m, obstacle, was_in_ego_lane);
        membership.is_in_ego_lane = obstacle.is_in_ego_lane;
        membership.lane_id = ego_model.EgoLaneId();
        membership.last_seen_sequence_num = frame->sequence_num();
      } else {
        obstacle.is_in_ego_lane = false;
      }
      const auto warm_it = sl_warm_starts_.find(obstacle.id);
      const double* prev_sl_s =
          warm_it != sl_warm_starts_.end() ? &warm_it->second : nullptr;
      bool frenet_projected = false;
      EnrichPredictionObstacle(ego, ego_speed_mps, timestamp_sec, frenet_path,
                               region_map, enrichment_options,
                               &accel_filters_[obstacle.id], prev_sl_s,
                               &obstacle, &frenet_projected,
                               obstacle.is_virtual
                                   ? nullptr
                                   : &histories_[obstacle.id]);
      if (frenet_projected) {
        sl_warm_starts_[obstacle.id] = obstacle.sl_coordinate.SL_s;
      } else {
        sl_warm_starts_.erase(obstacle.id);
      }
      LogProcessedObstacle(frame->sequence_num(), ego, enrichment_options,
                           obstacle);
    }
    PruneObstacleAccelFilters(world_model->processed_prediction_obstacles,
                              &accel_filters_);
    PruneObstacleSlWarmStarts(world_model->processed_prediction_obstacles,
                              &sl_warm_starts_);
    PruneObstacleHistories(world_model->processed_prediction_obstacles,
                           &histories_);
    PruneEgoLaneMembership(frame->sequence_num());
  } else {
    ego_lane_membership_.clear();
  }

  double trajectory_horizon_sec = 8.0;
  if (config != nullptr) {
    trajectory_horizon_sec =
        config->prediction_obstacle_collision.future_trajectory_horizon_sec;
  }
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    ApplyPredictionTrajectorySourcePolicy(&obstacle, trajectory_horizon_sec);
  }

  ClassifyProcessedObstacles(world_model, static_speed_threshold_mps,
                             static_displacement_threshold_m);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
