/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_merging_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/risk/risk_ordering.h"
#include "common/scene/scene_context.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kNearbySideAbsLM = 6.0;
constexpr double kNearbySideSMinM = -15.0;
constexpr double kNearbySideSMaxM = 20.0;

using classified_alarm::MetricStr;
using classified_alarm::SeverityName;
using classified_alarm::SideGapM;
using classified_alarm::SideLabel;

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

bool IsSameDirection(const WorldModelObstacle& obstacle, const EgoState& ego,
                     double max_heading_diff_deg) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.loc_heading)) {
    return false;
  }
  const double max_diff_rad =
      std::max(0.0, max_heading_diff_deg) * kDegToRad;
  const double heading_diff = std::fabs(
      geometry::NormalizeAngle(obstacle.heading - ego.loc_heading));
  return heading_diff <= max_diff_rad;
}

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::FRONT;
}

bool PassesMergingKinematics(bool left_side, const WorldModelObstacle& obstacle,
                             const EgoState& ego,
                             const SideMergingAlarmConfig& config) {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !IsSameDirection(obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  const double speed = std::hypot(obstacle.vx, obstacle.vy);
  const double lat_rate = classified_alarm::LateralRateForLatTtc(
      obstacle, config.use_frenet_lat_ttc);
  if (!std::isfinite(lat_rate) || !std::isfinite(speed) ||
      speed < config.min_speed_mps) {
    return false;
  }
  return LateralClosingTowardEgo(left_side, lat_rate) >=
         config.min_lat_closing_mps;
}

bool NearbySide(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySideSMinM &&
         s < kNearbySideSMaxM && std::fabs(l) < kNearbySideAbsLM;
}

// ROI: cut-in corridor or the matching side band.
bool InSideMergingRoi(const WorldModelObstacle& obstacle, bool left) {
  if (left) {
    return classified_alarm::InCutInArea(obstacle, true) ||
           obstacle.region.ego_left_area;
  }
  return classified_alarm::InCutInArea(obstacle, false) ||
         obstacle.region.ego_right_area;
}

// Lane-merge context: SceneRecognition ramp only (map_mark_info).
// Misses main-road merges without ramp mark — accepted by product.
bool HasLaneMergeContext(const Frame& frame) {
  const auto& scene = frame.world_model().scene_context;
  if (!scene.valid) {
    return false;
  }
  return scene.ramp.state == SceneState::APPROACH ||
         scene.ramp.state == SceneState::ON;
}

RiskSeverity GradeSideMerging(const WorldModelObstacle& obstacle, bool left,
                              bool right, const SideMergingAlarmConfig& config,
                              double ego_half_width_m, double* gap_m_out,
                              double* v_close_out, double* ttc_lat_out,
                              double* ttc_coll_out) {
  const bool side_coll =
      HasLeftBodyCollision(obstacle) || HasRightBodyCollision(obstacle);
  double ttc_coll = std::numeric_limits<double>::infinity();
  if (side_coll &&
      classified_alarm::HasMeaningfulTtc(obstacle.collision_info.ttc_sec)) {
    ttc_coll = obstacle.collision_info.ttc_sec;
  }

  double gap_m = SideGapM(obstacle, ego_half_width_m);
  if (!std::isfinite(gap_m)) {
    gap_m = std::numeric_limits<double>::infinity();
  }

  const double lat_rate = classified_alarm::LateralRateForLatTtc(
      obstacle, config.use_frenet_lat_ttc);
  double v_close = 0.0;
  if (left) {
    v_close = std::max(v_close, LateralClosingTowardEgo(true, lat_rate));
  }
  if (right) {
    v_close = std::max(v_close, LateralClosingTowardEgo(false, lat_rate));
  }
  if (!std::isfinite(v_close)) {
    v_close = 0.0;
  }

  const double ttc_lat = classified_alarm::LatTtcFromGap(
      gap_m, v_close, config.lat_ttc_safety_margin_m);

  if (gap_m_out != nullptr) {
    *gap_m_out = gap_m;
  }
  if (v_close_out != nullptr) {
    *v_close_out = v_close;
  }
  if (ttc_lat_out != nullptr) {
    *ttc_lat_out = ttc_lat;
  }
  if (ttc_coll_out != nullptr) {
    *ttc_coll_out = ttc_coll;
  }

  return classified_alarm::GradeMergeCutInSeverity(side_coll, ttc_coll, v_close,
                                                   ttc_lat, config);
}

bool BetterCandidate(RiskSeverity severity, double gap_m, double ttc_lat,
                     double ttc_coll, RiskSeverity best_severity,
                     double best_gap, double best_ttc_lat,
                     double best_ttc_coll) {
  const int p = RiskSeverityPriority(severity);
  const int bp = RiskSeverityPriority(best_severity);
  if (p != bp) {
    return p > bp;
  }
  const double coll_a = std::isfinite(ttc_coll)
                            ? ttc_coll
                            : std::numeric_limits<double>::infinity();
  const double coll_b = std::isfinite(best_ttc_coll)
                            ? best_ttc_coll
                            : std::numeric_limits<double>::infinity();
  if (coll_a != coll_b) {
    return coll_a < coll_b;
  }
  const double ttc_a =
      std::isfinite(ttc_lat) ? ttc_lat : std::numeric_limits<double>::infinity();
  const double ttc_b = std::isfinite(best_ttc_lat)
                           ? best_ttc_lat
                           : std::numeric_limits<double>::infinity();
  if (ttc_a != ttc_b) {
    return ttc_a < ttc_b;
  }
  const double gap_a =
      std::isfinite(gap_m) ? gap_m : std::numeric_limits<double>::infinity();
  const double gap_b =
      std::isfinite(best_gap) ? best_gap : std::numeric_limits<double>::infinity();
  return gap_a < gap_b;
}

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t side_n, bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (side_n == 0) {
    return "no_side_vehicle";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

SideMergingAlarmTask::SideMergingAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideMergingAlarmTask";
}

bool SideMergingAlarmTask::Init() { return true; }

void SideMergingAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool SideMergingAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const SideMergingAlarmConfig& config) const {
  return InSideMergingRoi(obstacle, true) &&
         PassesMergingKinematics(true, obstacle, ego, config);
}

bool SideMergingAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const SideMergingAlarmConfig& config) const {
  return InSideMergingRoi(obstacle, false) &&
         PassesMergingKinematics(false, obstacle, ego, config);
}

bool SideMergingAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideMergingAlarmConfig config;
  double ego_half_width_m = 1.3;
  EgoGeometryConfig ego_geometry;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.side_merging;
    ego_half_width_m = root.ego_geometry.ego_half_width_m;
    ego_geometry = root.ego_geometry;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_merging_warn;
  alarm->active = false;

  if (!config.enabled) {
    Reset();
    ADEBUG << "side merging enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "side merging miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  if (config.require_lane_merge_context && !HasLaneMergeContext(*frame)) {
    Reset();
    ADEBUG << "side merging: active=N miss=no_lane_merge_context";
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const RiskConfig risk_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config().risk
          : RiskConfig{};
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);
  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  uint32_t hit_id = 0;
  std::size_t nearby_n = 0;
  std::size_t side_n = 0;
  RiskSeverity best_severity = RiskSeverity::NONE;
  double best_gap = std::numeric_limits<double>::infinity();
  double best_ttc_lat = std::numeric_limits<double>::infinity();
  double best_v_close = 0.0;
  double best_ttc_coll = std::numeric_limits<double>::infinity();
  const char* best_gate = "-";
  const char* best_contact = "-";

  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }

    const bool left_cut_in = classified_alarm::InCutInArea(obstacle, true);
    const bool right_cut_in = classified_alarm::InCutInArea(obstacle, false);
    const bool left_side = obstacle.region.ego_left_area;
    const bool right_side = obstacle.region.ego_right_area;
    const bool left_roi = InSideMergingRoi(obstacle, true);
    const bool right_roi = InSideMergingRoi(obstacle, false);
    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);
    const bool nearby = NearbySide(obstacle);
    if (nearby) {
      ++nearby_n;
    }
    // Alarm/action require cut-in corridor or ego left/right side band.
    if (!left_roi && !right_roi) {
      continue;
    }
    ++side_n;

    const bool kin_L = PassesMergingKinematics(true, obstacle, ego, config);
    const bool kin_R = PassesMergingKinematics(false, obstacle, ego, config);
    if (!(kin_L || kin_R)) {
      ADEBUG << "side merging cand id=" << obstacle.id
             << " type=" << ObstacleTypeName(obstacle.type)
             << " cut_in=" << SideLabel(left_cut_in, right_cut_in)
             << " side=" << SideLabel(left_side, right_side)
             << " kin=N hit=N";
      continue;
    }

    const bool probe_left = (left_roi && kin_L) || left_coll;
    const bool probe_right = (right_roi && kin_R) || right_coll;
    if (!probe_left && !probe_right) {
      continue;
    }

    double gap_m = 0.0;
    double v_close = 0.0;
    double ttc_lat = 0.0;
    double ttc_coll = 0.0;
    RiskSeverity severity = GradeSideMerging(
        obstacle, probe_left, probe_right, config, ego_half_width_m, &gap_m,
        &v_close, &ttc_lat, &ttc_coll);

    const bool soft_ttc = classified_alarm::PassesLatTtc(
        v_close, ttc_lat, config.min_lat_closing_mps, config.warning_ttc_lat_sec);
    const double lat_rate = classified_alarm::LateralRateForLatTtc(
        obstacle, config.use_frenet_lat_ttc);
    const bool heading_L = classified_alarm::PassesInwardHeadingBoth(
        true, obstacle, config.min_inward_heading_deg);
    const bool heading_R = classified_alarm::PassesInwardHeadingBoth(
        false, obstacle, config.min_inward_heading_deg);
    const bool left_soft =
        soft_ttc && left_roi && kin_L && heading_L &&
        LateralClosingTowardEgo(true, lat_rate) >= config.min_lat_closing_mps;
    const bool right_soft =
        soft_ttc && right_roi && kin_R && heading_R &&
        LateralClosingTowardEgo(false, lat_rate) >= config.min_lat_closing_mps;
    const bool coll_action =
        RiskSeverityPriority(severity) >=
        RiskSeverityPriority(RiskSeverity::IMMINENT);
    // ROI + kinematics + inward heading on every severity. No occupancy skip.
    const bool left_hit =
        left_roi && kin_L && heading_L &&
        ((left_coll && coll_action) || left_soft);
    const bool right_hit =
        right_roi && kin_R && heading_R &&
        ((right_coll && coll_action) || right_soft);

    if (!(left_hit || right_hit) || severity == RiskSeverity::NONE) {
      if (soft_ttc && !(heading_L || heading_R)) {
        ADEBUG << "side merging cand id=" << obstacle.id
               << " miss=inward_both"
               << " inward_body_L="
               << classified_alarm::InwardHeadingDeg(true, obstacle)
               << " inward_vel_L="
               << classified_alarm::InwardVelocityHeadingDeg(true, obstacle);
      }
      ADEBUG << "side merging cand id=" << obstacle.id
             << " cut_in=" << SideLabel(left_cut_in, right_cut_in)
             << " side=" << SideLabel(left_side, right_side)
             << " kin=" << SideLabel(kin_L, kin_R)
             << " sev=" << SeverityName(severity)
             << " gap=" << MetricStr(gap_m) << " hit=N";
      continue;
    }

    const char* gate = "none";
    if (severity == RiskSeverity::CRITICAL) {
      gate = "coll_and_ttc_lat_crit";
    } else if (severity == RiskSeverity::IMMINENT) {
      gate = "coll_and_ttc_lat_imm";
    } else if (soft_ttc) {
      gate = "ttc_lat";
    }

    const char* contact = classified_alarm::ContactRegionName(
        obstacle.collision_info.contact_region);

    ADEBUG << "side merging cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " s=" << MetricStr(obstacle.sl_coordinate.SL_s)
           << " l=" << MetricStr(obstacle.sl_coordinate.SL_l)
           << " cut_in=" << SideLabel(left_cut_in, right_cut_in)
           << " side=" << SideLabel(left_side, right_side)
           << " kin=" << SideLabel(kin_L, kin_R)
           << " gate=" << gate << " sev=" << SeverityName(severity)
           << " gap=" << MetricStr(gap_m)
           << " v_close=" << MetricStr(v_close)
           << " ttc_lat=" << MetricStr(ttc_lat)
           << " ttc_coll=" << MetricStr(ttc_coll)
           << " contact=" << contact;

    severity =
        classified_alarm::CapLateralObstacleEvidenceSeverity(
            severity, obstacle, ego_geometry,
            frame->ego_model().HasChassis() &&
                frame->ego_model().Chassis().trailer_jointed);
    raw_hit = true;
    const bool critical =
        (left_coll || right_coll) &&
        classified_alarm::IsCriticalCollision(
            severity, obstacle, config.critical_ttc_coll_sec);
    if (!confirmation_.Observe(
            obstacle.id, required_frames, critical,
            risk_config.critical_confirm_frames)) {
      continue;
    }
    if (left_hit) {
      hit_left = true;
    }
    if (right_hit) {
      hit_right = true;
    }
    if (BetterCandidate(severity, gap_m, ttc_lat, ttc_coll, best_severity,
                        best_gap, best_ttc_lat, best_ttc_coll)) {
      best_severity = severity;
      best_gap = gap_m;
      best_ttc_lat = ttc_lat;
      best_v_close = v_close;
      best_ttc_coll = ttc_coll;
      best_gate = gate;
      best_contact =
          (gate != nullptr && std::strncmp(gate, "coll", 4) == 0) ? contact
                                                                  : "-";
      hit_id = obstacle.id;
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_severity != RiskSeverity::NONE;
  if (alarm->active) {
    // Suppress the duplicate class lamp only; always retain the risk evidence.
    if (config.suppress_when_potential_cut_in &&
        classified_alarm::HasEqualOrHigherLedgerTypeForTarget(
            frame->safety_codriver_model().risk_ledger,
            RiskType::POTENTIAL_CUT_IN, hit_id, best_severity)) {
      alarm->active = false;
    }
    if (hit_left) {
      alarms->left_warn.active = true;
    }
    if (hit_right) {
      alarms->right_warn.active = true;
    }
    if (best_severity == RiskSeverity::NONE) {
      best_severity = RiskSeverity::WARNING;
    }
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::SIDE_MERGING, best_severity, "side_merging",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id),
        std::nullopt, best_gap, best_ttc_lat, best_v_close);
  }

  std::string info;
  info.reserve(192);
  info += "side merging: active=";
  info += classified_alarm::Yn(alarm->active);
  info += " sev=";
  info += SeverityName(best_severity);
  info += " side=";
  info += SideLabel(hit_left, hit_right);
  info += " id=";
  info += std::to_string(hit_id);
  info += " gate=";
  info += best_gate;
  if (best_gate != nullptr && std::strncmp(best_gate, "coll", 4) == 0) {
    info += " contact=";
    info += best_contact;
    info += " ttc_coll=";
    info += MetricStr(best_ttc_coll);
    info += " ttc_lat=";
    info += MetricStr(best_ttc_lat);
  } else {
    info += " v_close=";
    info += MetricStr(best_v_close);
    if (std::isfinite(best_ttc_lat)) {
      info += " ttc_lat=";
      info += MetricStr(best_ttc_lat);
    }
  }
  info += " raw_pred=";
  info += std::to_string(raw_pred_n);
  info += " processed=";
  info += std::to_string(processed_n);
  info += " nearby=";
  info += std::to_string(nearby_n);
  info += " side=";
  info += std::to_string(side_n);
  info += " consec=";
  info += std::to_string(consecutive_hit_frames_);
  info += "/";
  info += std::to_string(required_frames);
  if (!alarm->active) {
    info += " miss=";
    info += MissReason(true, processed_n, side_n, raw_hit, alarm->active);
  }
  classified_alarm::LogClassifiedStatus(alarm->active, info);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
