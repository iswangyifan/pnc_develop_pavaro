/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/processing/prediction_obstacle_process_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/input/hnp_status.h"
#include "common/input/measurement_alignment.h"
#include "common/logger.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

double ProcessElapsedMs(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
}

void AddProcessPerfTrace(Frame* frame, const char* name, double duration_ms) {
  TaskTraceDebug trace;
  trace.name = std::string("PredictionObstacleProcessTask/") + name;
  trace.success = true;
  trace.duration_ms = duration_ms;
  frame->mutable_task_trace_debug()->push_back(std::move(trace));
}

constexpr double kMinimumObstacleDimensionM = 0.1;
// Generous physical bound; corrupt dimensions must not reach geometry loops.
constexpr double kMaximumObstacleDimensionM = 40.0;
// Accept signed and unsigned single-turn headings, including float rounding.
// This is an input plausibility gate, not the contract of NormalizeAngle.
constexpr double kMaximumRawObstacleHeadingRad = 2.0 * M_PI + 1.0e-6;
constexpr double kDefaultStaticSpeedThresholdMps = 0.2;
constexpr double kDefaultStaticDisplacementThresholdM = 0.5;
// Measurement-to-current time alignment gates, as planning
// AlignPredictionTime (latency) and AlignToPlanningTime (speed).
constexpr double kTimeAlignmentMaxLatencySec = 0.5;
constexpr double kTimeAlignmentMinSpeedMps = 0.5;

double HistoryObservationMaxAgeSec(const InputSnapshot& input,
                                  const SafetyGuardianConfig* config,
                                  double max_sample_gap_sec) {
  const bool align_time = config == nullptr ||
      config->prediction_obstacle_processing.time_alignment_enabled;
  const auto& batch = input.prediction_snapshot;
  const double published = batch.header().timestamp_sec();
  const double observed = PredictionObservationTime(batch, align_time);
  // Preserve the existing publication-age budget when switching history to
  // the earlier lidar timestamp. Continuous samples still use max_sample_gap.
  const double sensor_latency = IsMeasurementTimeValid(published) &&
                                      IsMeasurementTimeValid(observed)
                                  ? std::max(0.0, published - observed) : 0.0;
  const double topic_timeout = config != nullptr
      ? config->world_model.topic_timeout_sec : 1.0;
  return std::min(topic_timeout,
                  std::max(0.0, max_sample_gap_sec) + sensor_latency);
}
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
      centerline.size() < 2U ||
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
        << " direction_source=" << obstacle.direction_source
        << " native=(" << obstacle.native_vx << "," << obstacle.native_vy << ")"
        << " kalman=(" << obstacle.kalman_vx << "," << obstacle.kalman_vy << ")"
        << " fitted_heading=" << obstacle.fitted_heading
        << " has_fitted_direction=" << Yn(obstacle.has_fitted_direction)
        << " heading=" << obstacle.heading << " hdiff=" << heading_diff_deg
        << " ax=" << obstacle.ax << " ay=" << obstacle.ay
        << " lw=(" << obstacle.length << "," << obstacle.width << ")"
        << " has_acc=" << Yn(obstacle.has_acceleration)
        << " a_t=" << (obstacle.speed_accel_filter.valid
            ? std::to_string(obstacle.speed_accel_filter.accel_mps2) : "invalid");
}

bool IsValidDimension(double value) {
  return std::isfinite(value) && value > kMinimumObstacleDimensionM &&
         value <= kMaximumObstacleDimensionM;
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
  if (value > kMaximumObstacleDimensionM) {
    AWARN << "prediction obstacle invalid dimension id=" << obstacle.id
          << " " << dimension_name << "=" << value
          << " accepted_range=(" << kMinimumObstacleDimensionM << ","
          << kMaximumObstacleDimensionM << "] m";
  }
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
  options.speed_accel = processing.speed_accel;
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
  options.direction_source =
      config.prediction_obstacle_collision.obstacle_direction_source;
  options.history_window_sec = processing.history_window_sec;
  options.fitted_min_points = processing.fitted_min_points;
  options.fitted_min_dt_sec = processing.fitted_min_dt_sec;
  options.fitted_min_displacement_m = processing.fitted_min_displacement_m;
  options.fitted_min_speed_mps = processing.fitted_min_speed_mps;
  options.yaw_rate_fit_enabled = processing.yaw_rate_prediction_enabled;
  options.yaw_rate_fit_residual_gate_rad =
      processing.yaw_rate_fit_residual_gate_deg * M_PI / 180.0;
  options.yaw_rate_max_heading_motion_diff_rad =
      processing.yaw_rate_max_heading_motion_diff_deg * M_PI / 180.0;
  options.history_static_speed_mps = processing.history_static_speed_mps;
  options.history_moving_speed_mps = processing.history_moving_speed_mps;
  options.history_static_max_displacement_m =
      processing.history_static_max_displacement_m;
  options.history_fit_residual_gate_m = processing.history_fit_residual_gate_m;
  options.history_max_sample_gap_sec = processing.history_max_sample_gap_sec;
  options.history_max_dimension_change_m =
      processing.history_max_dimension_change_m;
  options.history_max_dimension_change_ratio =
      processing.history_max_dimension_change_ratio;
  options.history_static_confirm_samples =
      processing.history_static_confirm_samples;
  options.history_moving_confirm_samples =
      processing.history_moving_confirm_samples;
  return options;
}

void ClassifyProcessedObstacles(WorldModel* world_model,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m,
                                ObstacleHistoryMap* histories) {
  if (world_model == nullptr) {
    return;
  }
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    obstacle.legacy_is_static = IsStaticPredictionObstacle(
        obstacle, static_speed_threshold_mps, static_displacement_threshold_m);
    const auto history_it = histories->find(obstacle.id);
    if (history_it != histories->end() && !obstacle.history_fit_skipped) {
      ApplyLegacyStaticEvidence(obstacle.legacy_is_static, &history_it->second,
                                &obstacle);
    }
    obstacle.is_static =
        obstacle.legacy_is_static || obstacle.history_is_static;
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
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    injector_->internal()->risk_triggered_frenet_fit.Reset();
  }
  frenet_fit_shadow_.Reset();
  accel_filters_.clear();
  sl_warm_starts_.clear();
  ego_lane_membership_.clear();
  histories_.clear();
  ego_pose_history_.clear();
}

void PredictionObstacleProcessTask::UpdateEgoPoseHistory(const Frame& frame) {
  const auto& input = frame.input_snapshot();
  if (!frame.ego_model().HasState() || !frame.ego_model().State().valid) {
    ego_pose_history_.clear();
    return;
  }
  double t = frame.timestamp_sec();
  const bool has_localization =
      input.localization.received || input.localization_snapshot.has_header();
  if (has_localization) {
    t = input.localization_snapshot.header().timestamp_sec();
    if (!input.localization_snapshot.header().has_timestamp_sec() ||
        !std::isfinite(t) || t <= 0.0) {
      ego_pose_history_.clear();
      return;
    }
  } else if (input.prediction.received ||
             input.prediction_snapshot.has_header()) {
    // A real prediction without a timestamped localization cannot be aligned.
    ego_pose_history_.clear();
    return;
  }
  const auto& ego = frame.ego_model().State();
  if (!std::isfinite(t) || !std::isfinite(ego.world_x) ||
      !std::isfinite(ego.world_y) || !std::isfinite(ego.world_heading)) {
    ego_pose_history_.clear();
    return;
  }
  if (!ego_pose_history_.empty()) {
    const double dt = t - ego_pose_history_.back().timestamp_sec;
    if (std::abs(dt) <= 1.0e-6) return;
    if (dt < 0.0) Reset();
  }
  TimedEgoPose sample;
  sample.timestamp_sec = t;
  sample.ego = ego;
  ego_pose_history_.push_back(sample);
  while (ego_pose_history_.size() > 2 &&
         (t - ego_pose_history_.front().timestamp_sec > 2.0 ||
          ego_pose_history_.size() > 256U)) {
    ego_pose_history_.pop_front();
  }
}

bool PredictionObstacleProcessTask::MatchMeasurementPose(
    double timestamp_sec, double max_extrapolation_sec, EgoState* pose) const {
  if (!std::isfinite(timestamp_sec) || ego_pose_history_.empty()) return false;
  for (std::size_t i = 0; i < ego_pose_history_.size(); ++i) {
    const auto& b = ego_pose_history_[i];
    if (std::abs(timestamp_sec - b.timestamp_sec) <= 1.0e-6) {
      *pose = b.ego;
      return true;
    }
    if (i == 0 || timestamp_sec < ego_pose_history_[i - 1].timestamp_sec ||
        timestamp_sec > b.timestamp_sec)
      continue;
    const auto& a = ego_pose_history_[i - 1];
    const double dt = b.timestamp_sec - a.timestamp_sec;
    if (dt > 0.5) break;
    const double ratio = (timestamp_sec - a.timestamp_sec) / dt;
    *pose = b.ego;
    pose->world_x = a.ego.world_x + ratio * (b.ego.world_x - a.ego.world_x);
    pose->world_y = a.ego.world_y + ratio * (b.ego.world_y - a.ego.world_y);
    pose->world_heading = geometry::NormalizeAngle(
        a.ego.world_heading +
        ratio * geometry::NormalizeAngle(b.ego.world_heading -
                                         a.ego.world_heading));
    return true;
  }
  const auto& nearest = timestamp_sec < ego_pose_history_.front().timestamp_sec
                            ? ego_pose_history_.front()
                            : ego_pose_history_.back();
  const double dt = timestamp_sec - nearest.timestamp_sec;
  if (std::abs(dt) > max_extrapolation_sec + 1.0e-6) return false;
  *pose = nearest.ego;
  // Bounded constant-turn-rate extrapolation, including ego lateral velocity.
  const double h = pose->world_heading;
  const double yaw = pose->yaw_rate;
  if (!std::isfinite(yaw) || !std::isfinite(pose->speed_mps) ||
      !std::isfinite(pose->lateral_speed_mps))
    return false;
  const double next_h = h + yaw * dt;
  const double integral_cos = std::abs(yaw) > 1.0e-6
                                  ? (std::sin(next_h) - std::sin(h)) / yaw
                                  : std::cos(h) * dt;
  const double integral_sin = std::abs(yaw) > 1.0e-6
                                  ? (std::cos(h) - std::cos(next_h)) / yaw
                                  : std::sin(h) * dt;
  pose->world_x +=
      pose->speed_mps * integral_cos - pose->lateral_speed_mps * integral_sin;
  pose->world_y +=
      pose->speed_mps * integral_sin + pose->lateral_speed_mps * integral_cos;
  pose->world_heading = geometry::NormalizeAngle(next_h);
  return true;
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
  double reference_ms = 0.0, enrich_ms = 0.0, fit_ms = 0.0, log_ms = 0.0;
  UpdateEgoPoseHistory(*frame);

  auto* world_model = frame->mutable_world_model();
  auto* risk_fit = injector_ != nullptr && injector_->internal() != nullptr
                       ? &injector_->internal()->risk_triggered_frenet_fit
                       : nullptr;
  world_model->processed_prediction_obstacles.clear();
  world_model->has_processed_prediction_obstacles = false;
  if (!world_model->HasPredictionObstacles()) {
    if (risk_fit != nullptr) risk_fit->Reset();
    const double timeout = injector_ != nullptr && injector_->internal() != nullptr
        ? injector_->internal()->config().world_model.topic_timeout_sec : 1.0;
    for (auto it = histories_.begin(); it != histories_.end();) {
      const auto& history = it->second;
      if (!history.has_last_sample ||
          frame->timestamp_sec() - history.last_sample_time_sec > timeout) {
        accel_filters_.erase(it->first);
        sl_warm_starts_.erase(it->first);
        it = histories_.erase(it);
      } else {
        ++it;
      }
    }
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

  std::vector<std::size_t> alignment_failed_indices;
  world_model->processed_prediction_obstacles.reserve(
      world_model->prediction_obstacles.size());
  for (auto& obstacle : world_model->prediction_obstacles) {
    // Validate before alignment can normalize corrupt input into a plausible
    // direction. Retain the original observation for diagnostics.
    if (!std::isfinite(obstacle.heading) ||
        std::fabs(obstacle.heading) > kMaximumRawObstacleHeadingRad) {
      AWARN << "prediction obstacle invalid raw heading id=" << obstacle.id
            << " heading=" << obstacle.heading << " accepted_range=[-"
            << kMaximumRawObstacleHeadingRad << ","
            << kMaximumRawObstacleHeadingRad << "] rad";
      world_model->issues.emplace_back(ModelIssue{
          "PREDICTION_OBSTACLE_HEADING_INVALID",
          "prediction obstacle has invalid raw heading",
          std::to_string(obstacle.id), "heading", obstacle.heading, "rad", 0.0});
      continue;
    }
    if (!obstacle.has_measurement_timestamp) {
      const auto& input = frame->input_snapshot();
      const auto& batch = obstacle.is_virtual
          ? input.virtual_prediction_snapshot : input.prediction_snapshot;
      const auto time_it = input.virtual_prediction_measurement_times.find(
          obstacle.id);
      const double time = obstacle.is_virtual &&
              time_it != input.virtual_prediction_measurement_times.end()
          ? time_it->second
          : PredictionObservationTime(batch, !obstacle.is_virtual &&
                (config == nullptr || config->prediction_obstacle_processing
                                          .time_alignment_enabled));
      if (IsMeasurementTimeValid(time)) {
        obstacle.has_measurement_timestamp = true;
        obstacle.measurement_timestamp_sec = time;
      }
    }
    if (frame->ego_model().HasState() &&
        frame->ego_model().State().valid &&
        !obstacle.geometry_in_current_ego_frame &&
        (frame->aligned_input_snapshot().built ||
         obstacle.has_measurement_timestamp ||
         frame->input_snapshot().prediction.received ||
         frame->input_snapshot().has_virtual_prediction)) {
      EgoState source;
      const double max_extrapolation = config != nullptr
          ? config->prediction_obstacle_processing
                .history_pose_max_extrapolation_sec
          : 0.1;
      const auto& batch = frame->input_snapshot().prediction_snapshot;
      const auto match_pose = [&](double time, EgoState* pose) {
        return MatchMeasurementPose(time, max_extrapolation, pose);
      };
      source.valid = obstacle.has_measurement_timestamp &&
          (obstacle.is_virtual
               ? match_pose(obstacle.measurement_timestamp_sec, &source)
               : ResolvePredictionPose(batch, frame->ego_model().State(),
                     obstacle.measurement_timestamp_sec,
                     config == nullptr || config->prediction_obstacle_processing
                         .time_alignment_enabled,
                     match_pose, &source));
      if (source.valid) {
        AlignPredictionObstacleToEgo(source, frame->ego_model().State(),
                                     &obstacle);
        // The pose transform moves only ego; a reused measurement otherwise
        // falls back by v_obstacle * latency (about 1.5 m at 0.1 s).
        const double geometry_time =
            IsMeasurementTimeValid(
                frame->aligned_input_snapshot().geometry_timestamp_sec)
                ? frame->aligned_input_snapshot().geometry_timestamp_sec
                : ego_pose_history_.empty() ? frame->timestamp_sec()
                                           : ego_pose_history_.back().timestamp_sec;
        const double dt = geometry_time - obstacle.measurement_timestamp_sec;
        if ((config == nullptr ||
             config->prediction_obstacle_processing.time_alignment_enabled) &&
            std::fabs(dt) <= kTimeAlignmentMaxLatencySec) {
          const bool advance_pose = dt > 0.0 && obstacle.message_source == 0 &&
              !obstacle.is_static &&
              std::hypot(obstacle.vx, obstacle.vy) >= kTimeAlignmentMinSpeedMps;
          AdvancePredictionObstacleTime(dt, &obstacle, advance_pose);
        }
      } else {
        ModelIssue issue;
        issue.code = "PREDICTION_POSE_ALIGNMENT_UNAVAILABLE";
        issue.target_id = std::to_string(obstacle.id);
        issue.reason = "Cannot match observation pose; target omitted";
        world_model->issues.emplace_back(std::move(issue));
        alignment_failed_indices.push_back(static_cast<std::size_t>(
            &obstacle - world_model->prediction_obstacles.data()));
        continue;
      }
    }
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
    // Defer lead message_source to platoon only while HNP is in CONTROL.
    if (IsHnpControl(frame->input_snapshot()) &&
        IsLeadVehicleMessageSource(obstacle.message_source)) {
      ADEBUG << "processed obs skip lead_message_source id=" << obstacle.id
             << " message_source=" << obstacle.message_source
             << " hnp_control=1";
      continue;
    }
    if (ShouldDropRadarOnly(drop_radar_only, obstacle)) {
      ADEBUG << "processed obs skip radar_or_unset id=" << obstacle.id
             << " fusion_state=" << obstacle.fusion_state
             << " is_debug_obstacle=" << obstacle.is_debug_obstacle;
      continue;
    }

    world_model->processed_prediction_obstacles.emplace_back(obstacle);
    auto& processed = world_model->processed_prediction_obstacles.back();
    processed.native_vx = obstacle.vx;
    processed.native_vy = obstacle.vy;
  }

  std::size_t source_index = 0;
  world_model->prediction_obstacles.erase(
      std::remove_if(world_model->prediction_obstacles.begin(),
                     world_model->prediction_obstacles.end(),
                     [&](const WorldModelObstacle&) {
        return std::binary_search(alignment_failed_indices.begin(),
                                   alignment_failed_indices.end(),
                                   source_index++);
      }), world_model->prediction_obstacles.end());
  world_model->has_prediction_obstacles =
      !world_model->prediction_obstacles.empty();
  world_model->has_processed_prediction_obstacles =
      !world_model->processed_prediction_obstacles.empty();
  if (risk_fit != nullptr) {
    if (config != nullptr &&
        config->prediction_obstacle_processing.risk_triggered_frenet_fit_enabled &&
        config->prediction_obstacle_collision.obstacle_trajectory_source ==
            "history_fit") {
      risk_fit->BeginFrame(
          frame->sequence_num(), frame->timestamp_sec(),
          world_model->processed_prediction_obstacles,
          config->prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec);
    } else {
      risk_fit->Reset();
    }
  }
  if (!world_model->has_processed_prediction_obstacles) {
    frenet_fit_shadow_.Reset();
    // A fresh but unmatchable observation is not a disappearance. Keep the
    // bounded history for recovery, but never expose its old body as current.
    if (alignment_failed_indices.empty()) {
      accel_filters_.clear();
      sl_warm_starts_.clear();
      histories_.clear();
    }
    PruneEgoLaneMembership(frame->sequence_num());
    return true;
  }

  if (frame->ego_model().HasState() && frame->ego_model().State().valid) {
    const EgoState& ego = frame->ego_model().State();
    const auto predicted_path =
        frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
    const auto frenet_path = BuildEgoFrenetReferencePath(
        ego, world_model->QueryEgoHistoryPath(), predicted_path);
    PrepareEgoFrontProjection(ego, frenet_path, &enrichment_options);
    const EgoRegionMap* region_map =
        world_model->HasEgoRegionMap() ? &world_model->QueryEgoRegionMap()
                                       : nullptr;
    const double ego_speed_mps = frame->ego_model().SpeedMpsOr(ego.speed_mps);
    const double timestamp_sec = IsMeasurementTimeValid(
        frame->aligned_input_snapshot().geometry_timestamp_sec)
        ? frame->aligned_input_snapshot().geometry_timestamp_sec
        : ego_pose_history_.empty() ? frame->timestamp_sec()
                                    : ego_pose_history_.back().timestamp_sec;
    const auto& input = frame->input_snapshot();
    const auto& planning = input.planning_snapshot;
    const double lead_timeout = config != nullptr ? config->world_model.topic_timeout_sec : 0.5;
    double lead_s = 0.0;
    if (planning.has_message && planning.find_valid_leading_vehicle &&
        std::isfinite(planning.timestamp_sec) &&
        timestamp_sec - planning.timestamp_sec <= lead_timeout &&
        planning.timestamp_sec <= timestamp_sec + 0.1 &&
        std::isfinite(planning.heading_difference_deg) &&
        ProjectHistoryFitLead(frenet_path, planning.leading_vehicle_x,
                              planning.leading_vehicle_y, &lead_s)) {
      enrichment_options.fit_lead_s = lead_s;
      enrichment_options.fit_lead_heading = -planning.heading_difference_deg * M_PI / 180.0;
    }
    double batch_measurement_time = timestamp_sec;
    if (input.prediction.received || input.prediction_snapshot.has_header()) {
      batch_measurement_time = input.prediction_snapshot.header().timestamp_sec();
      if (!input.prediction_snapshot.header().has_timestamp_sec() ||
          !std::isfinite(batch_measurement_time) || batch_measurement_time <= 0.0) {
        batch_measurement_time = std::numeric_limits<double>::quiet_NaN();
      }
    }
    const double max_extrapolation =
        config != nullptr ? config->prediction_obstacle_processing
                                .history_pose_max_extrapolation_sec
                          : 0.1;
    const auto& ego_model = frame->ego_model();
    const auto& lane_centerline = ego_model.EgoLaneCenterlineTrajectory();
    const double lane_width_m = EgoLaneWidthM(*frame);
    const bool has_ego_lane =
        ego_model.HasEgoLaneId() && lane_centerline.size() >= 2U;
    const bool shadow_enabled = config != nullptr &&
        (config->prediction_obstacle_processing.frenet_fit_debug_enabled ||
         config->prediction_obstacle_collision.obstacle_trajectory_source == "history_fit");
    const auto reference_begin = std::chrono::steady_clock::now();
    if (shadow_enabled && std::isfinite(ego_speed_mps)) {
      std::vector<FrenetFitReference> references;
      const auto& snapshot = frame->reference_line_snapshot();
      references.reserve(snapshot.lines.size());
      if (snapshot.has_message) {
        for (const auto& line : snapshot.lines) {
          FrenetFitReference reference;
          reference.id = line.id;
          reference.type = line.type;
          reference.timestamp_sec = snapshot.timestamp_sec;
          const auto& trailer = config->ego_geometry.trailer;
          const bool jointed = ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
          const double rear = jointed && trailer.enabled
              ? trailer.tractor_rear_axle_to_hitch_m + trailer.hitch_to_trailer_axle_m +
                    trailer.trailer_rear_offset_m
              : config->ego_geometry.ego_rear_offset_m;
          double target_speed = ego_speed_mps;
          for (const auto& obstacle : world_model->processed_prediction_obstacles) {
            if (std::isfinite(obstacle.vx) && std::isfinite(obstacle.vy)) {
              target_speed = std::max(target_speed, std::hypot(obstacle.vx, obstacle.vy));
            }
          }
          reference.crop_rear_m = rear + 20.0 + target_speed *
              config->prediction_obstacle_processing.history_window_sec;
          reference.crop_front_m = config->ego_geometry.ego_front_offset_m +
              ego_speed_mps * 4.0;
          reference.points.reserve(line.points.size());
          for (const auto& p : line.points) {
            FrenetFitPoint point;
            point.x = p.x; point.y = p.y;
            reference.points.push_back(point);
          }
          references.push_back(std::move(reference));
        }
      }
      frenet_fit_shadow_.SelectReference(references, ego, timestamp_sec,
          config->world_model.topic_timeout_sec, lane_width_m);
    } else {
      frenet_fit_shadow_.Reset();
    }
    reference_ms = ProcessElapsedMs(reference_begin);
    if (!has_ego_lane) {
      // Do not carry a positive classification across a lane-data outage.
      ego_lane_membership_.clear();
    }
    for (auto& obstacle : world_model->processed_prediction_obstacles) {
      const double history_max_age_sec = obstacle.is_virtual
          ? enrichment_options.history_max_sample_gap_sec
          : HistoryObservationMaxAgeSec(input, config,
                enrichment_options.history_max_sample_gap_sec);
      double measurement_time = obstacle.has_measurement_timestamp
          ? obstacle.measurement_timestamp_sec : batch_measurement_time;
      EgoState measurement_ego;
      bool pose_valid = std::isfinite(measurement_time) &&
          MatchMeasurementPose(measurement_time, max_extrapolation, &measurement_ego);
      if (obstacle.geometry_in_current_ego_frame) {
        // Re-expressing the measurement in ego must preserve its original
        // world position and timestamp in history. Do not transform it twice.
        measurement_ego = ego;
        pose_valid = std::isfinite(measurement_time);
      }
      // Do not mistake lidar-to-publication latency for a sampling gap. Keep
      // the publication-age budget and the WorldModel observation-age cap.
      if (!ego_pose_history_.empty() &&
          std::max(timestamp_sec, ego_pose_history_.back().timestamp_sec) -
              measurement_time > history_max_age_sec) {
        pose_valid = false;
        measurement_time = std::numeric_limits<double>::quiet_NaN();
      }
      measurement_ego.valid = pose_valid;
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
      const auto enrich_begin = std::chrono::steady_clock::now();
      EnrichPredictionObstacle(
          ego, ego_speed_mps, timestamp_sec, frenet_path, region_map,
          enrichment_options, &accel_filters_[obstacle.id], prev_sl_s,
          &obstacle, &frenet_projected, &histories_[obstacle.id],
          &measurement_ego, measurement_time);
      enrich_ms += ProcessElapsedMs(enrich_begin);
      if (frenet_projected) {
        sl_warm_starts_[obstacle.id] = obstacle.sl_coordinate.SL_s;
      } else {
        sl_warm_starts_.erase(obstacle.id);
      }
      const auto fit_begin = std::chrono::steady_clock::now();
      if (obstacle.history_fit_skipped) {
        obstacle.frenet_fit = HistoryFitPrediction{};
        obstacle.frenet_fit.reason = "ahead_of_lead_20m_same_direction";
      } else if (shadow_enabled) {
        obstacle.frenet_fit = HistoryFitPrediction{};
        obstacle.frenet_fit.reason = "invalid_ego_speed";
        if (std::isfinite(ego_speed_mps)) {
          std::vector<FrenetFitPoint> history;
          history.reserve(histories_[obstacle.id].samples.size());
          const double c = std::cos(ego.world_heading);
          const double sn = std::sin(ego.world_heading);
          const bool reuse_history = obstacle.history_ego_frame.size() ==
              histories_[obstacle.id].samples.size();
          std::size_t history_index = 0;
          for (const auto& sample : histories_[obstacle.id].samples) {
            FrenetFitPoint point;
            if (reuse_history) {
              point.x = obstacle.history_ego_frame[history_index].x;
              point.y = obstacle.history_ego_frame[history_index].y;
            } else {
              const double cs = std::cos(sample.ego_world_heading);
              const double ss = std::sin(sample.ego_world_heading);
              const double dx = sample.ego_world_x + cs * sample.obstacle_x -
                  ss * sample.obstacle_y - ego.world_x;
              const double dy = sample.ego_world_y + ss * sample.obstacle_x +
                  cs * sample.obstacle_y - ego.world_y;
              point.x = c * dx + sn * dy;
              point.y = -sn * dx + c * dy;
            }
            point.t = sample.t - timestamp_sec;
            history.push_back(point);
            ++history_index;
          }
          const auto& trailer = config->ego_geometry.trailer;
          const bool jointed = ego_model.HasChassis() &&
                               ego_model.Chassis().trailer_jointed;
          const double rear = jointed
              ? trailer.tractor_rear_axle_to_hitch_m +
                trailer.hitch_to_trailer_axle_m + trailer.trailer_rear_offset_m
              : config->ego_geometry.ego_rear_offset_m;
          obstacle.frenet_fit = frenet_fit_shadow_.Calculate(obstacle.id,
              obstacle.x, obstacle.y, obstacle.heading, obstacle.length,
              obstacle.width, history, rear + 20.0,
              config->ego_geometry.ego_front_offset_m +
                  std::max(0.0, ego_speed_mps) * 4.0,
              lane_width_m,
              config->prediction_obstacle_collision.future_trajectory_horizon_sec,
              enrichment_options.fitted_min_points,
              enrichment_options.fitted_min_dt_sec,
              enrichment_options.history_fit_residual_gate_m,
              enrichment_options.history_max_sample_gap_sec, timestamp_sec,
              std::hypot(obstacle.native_vx, obstacle.native_vy),
              risk_fit != nullptr && risk_fit->ShouldForce(
                  obstacle.id, frame->sequence_num(), timestamp_sec,
                  config->prediction_obstacle_processing
                      .risk_triggered_frenet_fit_hold_sec),
              config->prediction_obstacle_processing
                  .frenet_fit_max_heading_diff_deg * M_PI / 180.0,
              config->prediction_obstacle_processing
                  .frenet_fit_heading_resume_deg * M_PI / 180.0,
              config->prediction_obstacle_processing
                  .frenet_fit_heading_resume_hold_sec,
              history_max_age_sec,
              config->prediction_obstacle_processing.frenet_lateral_decay,
              collision_rear_filter::ActiveRearLongitudinalX(
                  jointed, trailer, config->ego_geometry.ego_rear_offset_m),
              config->ego_geometry.ego_front_offset_m);
        }
        // Both history branches use endpoint displacement over the history
        // span. Keep SL/history diagnostics, but do not amplify
        // a slow direction to native speed or leave a path usable by lon-CA.
        if (!std::isfinite(obstacle.history_speed_mps) ||
            obstacle.history_speed_mps <=
                enrichment_options.fitted_min_speed_mps) {
          obstacle.frenet_fit.valid = false;
          obstacle.frenet_fit.prediction.clear();
          obstacle.frenet_fit.reason = "history_speed_below_threshold";
        }
        if (!obstacle.frenet_fit.valid && obstacle.has_fitted_direction) {
          obstacle.frenet_fit.prediction.clear();
          const double horizon = config->prediction_obstacle_collision.future_trajectory_horizon_sec;
          const double speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
          for (int step = 0; step <= static_cast<int>(std::ceil(horizon / 0.2)); ++step) {
            const double t = std::min(horizon, step * 0.2);
            FrenetFitPoint p;
            p.t = t;
            p.x = obstacle.x + speed * std::cos(obstacle.fitted_heading) * t;
            p.y = obstacle.y + speed * std::sin(obstacle.fitted_heading) * t;
            obstacle.frenet_fit.prediction.push_back(p);
          }
        }
        // Observed turning toward parallel may only cancel a collision the
        // straight history prediction finds; it never adds one. Keep it as a
        // separate path so frenet_fit and every other consumer are unchanged.
        const auto& processing = config->prediction_obstacle_processing;
        obstacle.yaw_rate_fit = HistoryFitPrediction{};
        if (processing.yaw_rate_prediction_enabled) {
          BuildYawRateHistoryFit(
              obstacle, frenet_path,
              config->prediction_obstacle_collision.future_trajectory_horizon_sec,
              processing.yaw_rate_min_abs_degps * M_PI / 180.0,
              processing.yaw_rate_min_relative_heading_deg * M_PI / 180.0,
              &obstacle.yaw_rate_fit);
        }
      }
      fit_ms += ProcessElapsedMs(fit_begin);
      AINFO << "REF_LINE_FIT frame=" << frame->sequence_num()
            << " obstacle=" << obstacle.id
            << " reference=" << obstacle.frenet_fit.reference_id
            << " valid=" << obstacle.frenet_fit.valid
            << " reason=" << obstacle.frenet_fit.reason;
      if (obstacle.has_history_yaw_rate) {
        AINFO << "YAW_RATE_FIT frame=" << frame->sequence_num()
              << " obstacle=" << obstacle.id
              << " valid=" << obstacle.yaw_rate_fit.valid
              << " reason=" << obstacle.yaw_rate_fit.reason
              << " reference=" << obstacle.yaw_rate_fit.reference_type
              << " yaw_rate=" << obstacle.history_yaw_rate_radps
              << " rel_heading_deg="
              << obstacle.yaw_rate_fit.relative_heading_deg;
      }
      const auto log_begin = std::chrono::steady_clock::now();
      LogProcessedObstacle(frame->sequence_num(), ego, enrichment_options,
                           obstacle);
      log_ms += ProcessElapsedMs(log_begin);
    }
    PruneObstacleAccelFilters(world_model->processed_prediction_obstacles,
                              &accel_filters_);
    PruneObstacleSlWarmStarts(world_model->processed_prediction_obstacles,
                              &sl_warm_starts_);
    PruneObstacleHistories(world_model->processed_prediction_obstacles,
                           &histories_);
    PruneEgoLaneMembership(frame->sequence_num());
  } else {
    frenet_fit_shadow_.Reset();
    ego_lane_membership_.clear();
    histories_.clear();
    accel_filters_.clear();
    sl_warm_starts_.clear();
  }

  const auto policy_begin = std::chrono::steady_clock::now();
  double trajectory_horizon_sec = 8.0;
  if (config != nullptr) {
    trajectory_horizon_sec =
        config->prediction_obstacle_collision.future_trajectory_horizon_sec;
  }
  const WrongWayVehicleAlarmConfig oncoming_config = config != nullptr
      ? config->classified_risk.wrong_way_vehicle : WrongWayVehicleAlarmConfig{};
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    ApplyPredictionTrajectorySourcePolicy(&obstacle, trajectory_horizon_sec);
    obstacle.is_oncoming_vehicle = frame->ego_model().HasState() &&
        classified_alarm::IsOncomingVehicle(
            obstacle, frame->ego_model().State(), oncoming_config);
  }

  const double policy_ms = ProcessElapsedMs(policy_begin);
  const auto classification_begin = std::chrono::steady_clock::now();
  ClassifyProcessedObstacles(world_model, static_speed_threshold_mps,
                             static_displacement_threshold_m, &histories_);
  const double classification_ms = ProcessElapsedMs(classification_begin);
  const auto collision_begin = std::chrono::steady_clock::now();
  const PredictionObstacleCollisionConfig collision = config != nullptr
        ? config->prediction_obstacle_collision : PredictionObstacleCollisionConfig{};
  const double ego_front_offset_m =
      config != nullptr ? config->ego_geometry.ego_front_offset_m : 6.521;
  const double ego_half_width_m =
      config != nullptr ? config->ego_geometry.ego_half_width_m : 1.3;
  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    obstacle.collision_prediction_cached = true;
    obstacle.collision_prediction_config_source = collision.obstacle_trajectory_source;
    obstacle.collision_prediction_config_kinematic = collision.use_kinematic_trajectory;
    obstacle.collision_prediction_horizon_sec = collision.future_trajectory_horizon_sec;
    if (obstacle.is_static) {
      auto& hist = histories_[obstacle.id];
      hist.lon_ca_active = false;
      hist.lon_ca_enter_streak = 0;
      hist.lon_ca_exit_streak = 0;
      obstacle.lon_ca_active = false;
      obstacle.collision_prediction_trajectories.clear();
      obstacle.yaw_rate_relief_trajectories.clear();
      obstacle.collision_prediction_source = "static";
      obstacle.collision_prediction_reason = "static_obstacle";
      continue;
    }
    double a_lon = 0.0;
    double v_lon = 0.0;
    const bool corridor_ok = EvaluateLonCaCorridorCandidate(
        obstacle, ego_front_offset_m, ego_half_width_m, collision, &a_lon,
        &v_lon);
    auto& hist = histories_[obstacle.id];
    const auto& speed_filter = obstacle.speed_accel_filter;
    if (!speed_filter.valid && speed_filter.status != "duplicate") {
      hist.lon_ca_active = false;
      hist.lon_ca_enter_streak = 0;
      hist.lon_ca_exit_streak = 0;
    }
    UpdateLonCaGate(collision, corridor_ok, a_lon, v_lon,
                    obstacle.sl_coordinate.path_heading, &hist.lon_ca_active,
                    &hist.lon_ca_enter_streak, &hist.lon_ca_exit_streak,
                    &obstacle, speed_filter.new_sample);
    // Enrichment already selected direction at native speed. Activating CA
    // changes the future acceleration, not the current velocity contract.
    obstacle.collision_prediction_trajectories = SelectCollisionTrajectories(
        obstacle, collision, &obstacle.collision_prediction_source,
        &obstacle.collision_prediction_reason);
    obstacle.yaw_rate_relief_trajectories =
        SelectYawRateReliefTrajectories(obstacle, collision);
  }
  const double collision_ms = ProcessElapsedMs(collision_begin);
  AddProcessPerfTrace(frame, "ReferencePreparation", reference_ms);
  AddProcessPerfTrace(frame, "ObstacleEnrichment", enrich_ms);
  AddProcessPerfTrace(frame, "HistoryFit", fit_ms);
  AddProcessPerfTrace(frame, "ObstacleLogging", log_ms);
  AddProcessPerfTrace(frame, "PredictionSourcePolicy", policy_ms);
  AddProcessPerfTrace(frame, "MotionClassification", classification_ms);
  AddProcessPerfTrace(frame, "CollisionTrajectoryBuild", collision_ms);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
