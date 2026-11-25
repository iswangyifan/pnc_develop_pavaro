/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>

#include "common/ego/ego_model.h"
#include "common/frame/frame.h"
#include "common/logger.h"
#include "common/primary_driver/primary_driver_model.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/lane_deviation_side.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyRearSMinM = -80.0;
constexpr double kNearbyRearAbsLM = 6.0;

// Vehicle-frame lateral gate for obstacle HMI side (Planning: +y = left).
constexpr double kLaneChangeLateralEpsM = 0.2;
// PerceptionObstacle.fusion_state: 2=radar-only, 0=unset. Rear-fast alarm and
// control ignore these even when process kept them (is_debug_obstacle==1).
constexpr int32_t kRadarOnlyFusionState = 2;
constexpr int32_t kUnsetFusionState = 0;

using LaneChangeSide = lane_intent::LaneChangeSide;

struct RearFastPick {
  RiskSeverity severity = RiskSeverity::NONE;
  const WorldModelObstacle* obstacle = nullptr;
  uint32_t id = 0;
  const char* gate = nullptr;
  double gap_m = 1.0e9;
};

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

const char* SideChar(LaneChangeSide side) {
  return classified_alarm::SideLabel(side == LaneChangeSide::kLeft,
                                     side == LaneChangeSide::kRight);
}

bool IsRearFastTarget(const WorldModelObstacle& obstacle) {
  return classified_alarm::IsVehicle(obstacle) ||
         classified_alarm::IsCyclist(obstacle);
}

bool IsRadarOnlyOrUnsetFusion(const WorldModelObstacle& obstacle) {
  return obstacle.fusion_state == kRadarOnlyFusionState ||
         obstacle.fusion_state == kUnsetFusionState;
}

bool NearbyRear(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s < 0.0 &&
         s > kNearbyRearSMinM && std::fabs(l) < kNearbyRearAbsLM;
}

double RearGapTtcSec(const WorldModelObstacle& obstacle, double gap_m) {
  return classified_alarm::SolveClosingTtcSec(gap_m, obstacle.vel_x_rel, 0.0);
}

LaneChangeSide SideFromLateralM(double lateral_m) {
  if (!std::isfinite(lateral_m)) {
    return LaneChangeSide::kNone;
  }
  if (lateral_m > kLaneChangeLateralEpsM) {
    return LaneChangeSide::kLeft;
  }
  if (lateral_m < -kLaneChangeLateralEpsM) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

// Target side: Planning +y / +SL_l = left. Prefer Frenet l; fall back to y.
// |lateral| ≤ 0.2 m stays unknown and does not match a deviation side.
LaneChangeSide InferObstacleHmiSide(const WorldModelObstacle& obstacle) {
  const LaneChangeSide from_l = SideFromLateralM(obstacle.sl_coordinate.SL_l);
  if (from_l != LaneChangeSide::kNone) {
    return from_l;
  }
  return SideFromLateralM(obstacle.y);
}

const char* MissReason(bool enabled, LaneChangeSide side,
                       std::size_t processed_n, std::size_t rear_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (side == LaneChangeSide::kNone) {
    return "no_deviation_side";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (rear_n == 0) {
    return "no_rear_target";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

void LogRearFastCandidate(const WorldModelObstacle& obstacle,
                          const EgoState& ego,
                          const RearFastApproachingAlarmConfig& config,
                          bool in_rear, bool side_match, bool rear_ok, bool hit,
                          LaneChangeSide obs_side, bool deviation_left,
                          double gap_ttc, const char* gate) {
  ADEBUG << "rear approaching cand id=" << obstacle.id
         << " type=" << ObstacleTypeName(obstacle.type)
         << " s=" << obstacle.sl_coordinate.SL_s
         << " l=" << obstacle.sl_coordinate.SL_l
         << " vx_rel=" << obstacle.vel_x_rel << "/"
         << config.min_closing_speed_mps
         << " rear=" << classified_alarm::Yn(in_rear)
         << " hd=" << classified_alarm::HeadingAbsDiffDeg(obstacle, ego) << "/"
         << config.same_direction_heading_deg
         << " obs_side=" << SideChar(obs_side)
         << " lc=" << (deviation_left ? "L" : "R")
         << " side_match=" << classified_alarm::Yn(side_match)
         << " rear_ok=" << classified_alarm::Yn(rear_ok)
         << " gap_ttc=" << gap_ttc << "/" << config.ttc_sec << " gate=" << gate
         << " hit=" << classified_alarm::Yn(hit);
}

std::string BuildRearFastStatus(bool active, RiskSeverity severity,
                                bool deviation_left, bool hmi_lamp_left,
                                const char* lc_source, int lane_change_status,
                                std::size_t raw_pred_n, std::size_t processed_n,
                                std::size_t nearby_n, std::size_t rear_n,
                                uint32_t hit_id,
                                const WorldModelObstacle* hit_obstacle,
                                std::size_t consecutive_hit_frames,
                                std::size_t required_frames, bool raw_hit,
                                LaneChangeSide lc_side) {
  std::ostringstream info;
  info << "rear approaching: active=" << classified_alarm::Yn(active)
       << " sev=" << classified_alarm::SeverityName(severity)
       << " lc=" << (deviation_left ? "L" : "R")
       << " hmi=" << (hmi_lamp_left ? "L" : "R") << " lc_src=" << lc_source
       << " lc_status=" << lane_change_status << " raw_pred=" << raw_pred_n
       << " processed=" << processed_n << " nearby=" << nearby_n
       << " rear=" << rear_n << " hit_id=" << hit_id;
  if (hit_obstacle != nullptr && hit_obstacle->collision_info.has_collision &&
      classified_alarm::HasMeaningfulTtc(
          hit_obstacle->collision_info.ttc_sec)) {
    info << " ttc_coll=" << hit_obstacle->collision_info.ttc_sec;
  }
  info << " consecutive=" << consecutive_hit_frames << "/" << required_frames
       << " raw_hit=" << classified_alarm::Yn(raw_hit);
  if (!active) {
    info << " miss="
         << MissReason(true, lc_side, processed_n, rear_n, raw_hit, active);
  }
  return info.str();
}

// Lamps follow the hit obstacle HMI side (fallback to deviation side when
// unknown). Ledger forbid follows the ego deviation side — not the lamp side.
void EmitRearFastOutput(Frame* frame, bool active, RiskSeverity severity,
                        bool deviation_left, bool hmi_lamp_left,
                        const WorldModelObstacle* hit_obstacle,
                        bool allow_non_primary_imminent_control,
                        const char* gate, double gap_m) {
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  alarms->rear_fast_approach_veh_warn.active = active;
  if (!active) {
    return;
  }
  // Direction lamps only: left or right. The rear lamp stays off.
  // Same-ID class-lamp priority vs side_squeeze is applied once in
  // ClassifiedRiskTask (SuppressSameIdClassifiedHmiAlarms); keep lamp+ledger.
  if (hmi_lamp_left) {
    alarms->left_warn.active = true;
  } else {
    alarms->right_warn.active = true;
  }
  classified_alarm::AppendClassifiedEvidenceWithSeverity(
      &frame->mutable_safety_codriver_model()->risk_ledger,
      RiskType::REAR_FAST_APPROACH, severity, "rear_fast_approach",
      RiskDirection::REAR, deviation_left /*forbid_left*/,
      !deviation_left /*forbid_right*/, true /*allow_brake*/, hit_obstacle,
      std::nullopt, 1.0e9, 1.0e9, 0.0, nullptr, ObstacleNearDebugFields{},
      allow_non_primary_imminent_control,
      classified_alarm::MakeCollisionExtra(gate, hit_obstacle, gap_m));
}

}  // namespace

RearFastApproachingAlarmTask::RearFastApproachingAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "RearFastApproachingAlarmTask";
}

bool RearFastApproachingAlarmTask::Init() { return true; }

void RearFastApproachingAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool RearFastApproachingAlarmTask::EvaluateRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const RearFastApproachingAlarmConfig& config, double ego_rear_x) const {
  if (!IsRearFastTarget(obstacle)) {
    return false;
  }
  // Drop radar-only / unset fusion for rear-fast warn + control evidence.
  if (IsRadarOnlyOrUnsetFusion(obstacle)) {
    return false;
  }
  if (!obstacle.region.ego_rear_area) {
    return false;
  }
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || obstacle.vel_x_rel <= 0.0) {
    return false;
  }
  if (obstacle.vel_x_rel < std::max(0.0, config.min_closing_speed_mps)) {
    return false;
  }
  const double gap_m = RearApproachGapM(obstacle, ego_rear_x);
  if (!(std::isfinite(gap_m) && gap_m > 0.0)) {
    return false;
  }
  const double gap_ttc = RearGapTtcSec(obstacle, gap_m);
  return std::isfinite(gap_ttc) && gap_ttc < config.ttc_sec;
}

bool RearFastApproachingAlarmTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  RearFastApproachingAlarmConfig config;
  EgoGeometryConfig ego_geometry;
  LaneDeviationConfig lane_deviation;
  RiskConfig risk_config;
  double ego_half_width_m = 1.3;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.rear_fast_approaching;
    allow_non_primary_imminent_control =
        root.classified_risk.allow_non_primary_imminent_control;
    ego_geometry = root.ego_geometry;
    lane_deviation = root.lane_deviation;
    risk_config = root.risk;
    ego_half_width_m = ego_geometry.ego_half_width_m;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->rear_fast_approach_veh_warn;
  alarm->active = false;
  if (!config.enabled) {
    Reset();
    ADEBUG << "rear approaching enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "rear approaching miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const auto& planning = frame->primary_driver_model().Planning();
  const char* lc_source = "none";
  const LaneChangeSide lc_side = lane_intent::ResolveDeviationSide(
      *frame, ego_half_width_m, lane_deviation.path_lateral_eps_m,
      lane_deviation.path_sample_s_min_m, lane_deviation.path_sample_s_max_m,
      config.deviation_source_mask, &lc_source);
  if (lc_side == LaneChangeSide::kNone) {
    Reset();
    ADEBUG << "rear approaching miss=no_deviation_side lc_status="
           << planning.lane_change_status;
    return true;
  }
  const bool deviation_left = lc_side == LaneChangeSide::kLeft;

  const EgoState& ego = frame->ego_model().State();
  const bool trailer_jointed = frame->ego_model().HasChassis() &&
                               frame->ego_model().Chassis().trailer_jointed;
  const double ego_rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, ego_geometry.trailer, ego_geometry.ego_rear_offset_m);
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           risk_config.confirmation_max_gap_sec);
  RearFastPick best;
  bool raw_hit = false;
  std::size_t rear_n = 0;
  std::size_t nearby_n = 0;
  for (const auto& obstacle : processed) {
    const bool is_target = IsRearFastTarget(obstacle);
    const bool in_rear = obstacle.region.ego_rear_area;
    const bool nearby = NearbyRear(obstacle);
    if (is_target && in_rear) {
      ++rear_n;
    }
    if (is_target && nearby) {
      ++nearby_n;
    }
    // NearbyRear widens debug candidates; EvaluateRear still requires
    // ego_rear_area.
    if (!(is_target && (in_rear || nearby))) {
      continue;
    }
    const LaneChangeSide obs_side = InferObstacleHmiSide(obstacle);
    const bool side_match = obs_side == lc_side;
    const bool rear_ok = EvaluateRear(obstacle, ego, config, ego_rear_x);
    const bool hit = rear_ok && side_match;
    const double gap_m = RearApproachGapM(obstacle, ego_rear_x);
    const double gap_ttc =
        (std::isfinite(obstacle.vel_x_rel) && obstacle.vel_x_rel > 0.0 &&
         std::isfinite(gap_m) && gap_m > 0.0)
            ? RearGapTtcSec(obstacle, gap_m)
            : 1.0e9;
    const char* gate = "none";
    if (hit) {
      gate = "gap_ttc";
    } else if (IsRadarOnlyOrUnsetFusion(obstacle)) {
      gate = "radar_only_or_unset_fusion";
    } else if (!in_rear) {
      gate = "not_rear";
    } else if (!rear_ok) {
      gate = "fail_evaluate_rear";
    } else {
      gate = "side_mismatch";
    }

    LogRearFastCandidate(obstacle, ego, config, in_rear, side_match, rear_ok,
                         hit, obs_side, deviation_left, gap_ttc, gate);
    if (hit) {
      raw_hit = true;
      RiskSeverity severity = RiskSeverity::WARNING;
      if (config.upgrade_enabled &&
          obstacle.collision_info.has_collision &&
          classified_alarm::HasMeaningfulTtc(
              obstacle.collision_info.ttc_sec) &&
          obstacle.collision_info.ttc_sec <= config.imminent_ttc_coll_sec) {
        severity = RiskSeverity::IMMINENT;
      }
      const bool confirmed =
          confirmation_.Observe(obstacle.id, required_frames);
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           severity, obstacle, best.severity, best.obstacle)) {
        best.obstacle = &obstacle;
        best.severity = severity;
        best.id = obstacle.id;
        best.gate = gate;
        best.gap_m = gap_m;
      }
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(best.id);
  const bool active = best.obstacle != nullptr;
  const WorldModelObstacle* hit_obstacle = best.obstacle;
  const LaneChangeSide hmi_side = hit_obstacle != nullptr
                                      ? InferObstacleHmiSide(*hit_obstacle)
                                      : LaneChangeSide::kNone;
  const bool hmi_lamp_left =
      hmi_side == LaneChangeSide::kLeft ||
      (hmi_side == LaneChangeSide::kNone && deviation_left);
  const RiskSeverity severity = active ? best.severity : RiskSeverity::NONE;

  EmitRearFastOutput(frame, active, severity, deviation_left, hmi_lamp_left,
                     hit_obstacle, allow_non_primary_imminent_control,
                     best.gate, best.gap_m);

  classified_alarm::LogClassifiedStatus(
      active,
      BuildRearFastStatus(active, severity, deviation_left, hmi_lamp_left,
                          lc_source, planning.lane_change_status, raw_pred_n,
                          processed_n, nearby_n, rear_n, best.id, hit_obstacle,
                          consecutive_hit_frames_, required_frames, raw_hit,
                          lc_side));
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
