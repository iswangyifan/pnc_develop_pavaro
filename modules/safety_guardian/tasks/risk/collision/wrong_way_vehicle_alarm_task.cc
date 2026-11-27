/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "common/logger.h"
#include "common/safety_codriver/alarm_output.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyAbsLM = 6.0;
constexpr double kNearbySMinM = -2.0;
constexpr double kNearbySMaxM = 40.0;
constexpr double kCollisionUnsetSentinel = 1.0e8;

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

bool InFrontCorridorOrFrontCollision(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return true;
  }
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

bool NearbyFront(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySMinM &&
         s < kNearbySMaxM && std::fabs(l) < kNearbyAbsLM;
}

bool CollisionValueSet(double value) {
  return std::isfinite(value) && value < kCollisionUnsetSentinel;
}

bool PassesCollisionTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision || !CollisionValueSet(collision.ttc_sec)) {
    return false;
  }
  return collision.ttc_sec >= 0.0 && collision.ttc_sec < ttc_sec;
}

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vehicle_n, std::size_t front_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vehicle_n == 0) {
    return "no_vehicle";
  }
  if (front_n == 0) {
    return "not_front";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

void SetOneDirectionFromRegion(AlarmOutput* alarms,
                              const WorldModelObstacle& obstacle) {
  if (alarms == nullptr) {
    return;
  }
  const auto& region = obstacle.region;
  const bool left = region.ego_left_high_risk_area || region.ego_left_area ||
                    region.left_crossing_area;
  const bool right = region.ego_right_high_risk_area || region.ego_right_area ||
                     region.right_crossing_area;
  if (left && !right) {
    alarms->left_warn.active = true;
    return;
  }
  if (right && !left) {
    alarms->right_warn.active = true;
    return;
  }
  if (left && right) {
    if (std::isfinite(obstacle.sl_coordinate.SL_l) &&
        obstacle.sl_coordinate.SL_l < 0.0) {
      alarms->right_warn.active = true;
    } else {
      alarms->left_warn.active = true;
    }
    return;
  }
  alarms->front_warn.active = true;
}

}  // namespace

WrongWayVehicleAlarmTask::WrongWayVehicleAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "WrongWayVehicleAlarmTask";
}

bool WrongWayVehicleAlarmTask::Init() { return true; }

void WrongWayVehicleAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool WrongWayVehicleAlarmTask::EvaluateWrongWay(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const WrongWayVehicleAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !InFrontCorridorOrFrontCollision(obstacle)) {
    return false;
  }
  if (classified_alarm::ObstacleSpeedMps(obstacle) < config.min_speed_mps) {
    return false;
  }
  if (!classified_alarm::IsOncomingVehicle(obstacle, ego, config)) {
    return false;
  }
  // Speed already ≥ min_speed_mps, so is_static is ignored: a moving
  // oncoming vehicle must still have body-overlap collision TTC.
  return PassesCollisionTtc(obstacle, config.ttc_sec);
}

bool WrongWayVehicleAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  WrongWayVehicleAlarmConfig config;
  double ego_front_offset_m = 6.521;
  double ego_half_width_m = 1.3;
  const std::vector<double>* safety_dist_speed_kph = nullptr;
  const std::vector<double>* safety_dist_m = nullptr;
  double decel_gain = 1.0;
  double response_time_sec = kLonBrakeResponseTimeSec;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.wrong_way_vehicle;
    allow_non_primary_imminent_control =
        root.risk.allow_non_primary_imminent_control;
    ego_front_offset_m = root.ego_geometry.ego_front_offset_m;
    ego_half_width_m = root.ego_geometry.ego_half_width_m;
    safety_dist_speed_kph = &root.lon_brake.safety_dist_speed_kph;
    safety_dist_m = &root.lon_brake.safety_dist_m;
    decel_gain = root.lon_brake.decel_gain;
    response_time_sec = root.lon_brake.response_time_sec;
  }

  static const SafetyGuardianConfig default_root;
  const auto& root_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config()
          : default_root;
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->wrong_way_veh_warn;
  alarm->active = false;
  if (!config.enabled) {
    Reset();
    ADEBUG << "wrong-way enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "wrong-way miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           root_config.risk.confirmation_max_gap_sec);
  RiskSeverity best_severity = RiskSeverity::NONE;
  auto grade_params = classified_alarm::MakeTtcAndDecelProximityParams(
      config, config.ttc_sec, safety_dist_speed_kph, safety_dist_m, decel_gain,
      response_time_sec);
  classified_alarm::ConfigureForwardGrade(root_config, frame->ego_model(),
                                          frame->world_model(), &grade_params);
  bool raw_hit = false;
  const WorldModelObstacle* hit_obstacle = nullptr;
  const char* best_gate = nullptr;
  uint32_t hit_id = 0;
  std::size_t vehicle_n = 0;
  std::size_t nearby_n = 0;
  std::size_t front_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    ++vehicle_n;
    const bool in_front = InFrontCorridorOrFrontCollision(obstacle);
    const bool nearby = NearbyFront(obstacle);
    if (in_front) {
      ++front_n;
    }
    if (nearby) {
      ++nearby_n;
    }
    if (!in_front && !nearby) {
      continue;
    }

    const double speed = classified_alarm::ObstacleSpeedMps(obstacle);
    const bool speed_ok = speed >= config.min_speed_mps;
    const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
    const bool opposite =
        classified_alarm::IsOncomingVehicle(obstacle, ego, config);
    const bool collision_ttc_ok =
        PassesCollisionTtc(obstacle, config.ttc_sec);
    const bool hit = EvaluateWrongWay(obstacle, ego, config);

    const char* gate = "none";
    if (hit) {
      gate = "wrong_way_coll";
    } else if (!in_front) {
      gate = "not_front";
    } else if (!speed_ok) {
      gate = "slow";
    } else if (!opposite) {
      gate = "not_opp";
    } else if (!collision_ttc_ok) {
      gate = "coll_ttc";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "wrong-way cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " static=" << classified_alarm::Yn(obstacle.is_static)
           << " s=" << obstacle.sl_coordinate.SL_s
           << " l=" << obstacle.sl_coordinate.SL_l
           << " l_dot=" << obstacle.sl_coordinate.SL_l_dot << " v=" << speed
           << "/" << config.min_speed_mps << " hd=" << hd_deg << "/"
           << config.min_heading_diff_deg
           << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
           << " coll="
           << classified_alarm::Yn(obstacle.collision_info.has_collision)
           << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
           << " contact="
           << classified_alarm::ContactRegionName(
                  obstacle.collision_info.contact_region)
           << " coll_ttc=" << obstacle.collision_info.ttc_sec << "/"
           << config.ttc_sec
           << " coll_ttc_ok=" << classified_alarm::Yn(collision_ttc_ok)
           << " opp=" << classified_alarm::Yn(opposite) << " gate=" << gate
           << " hit=" << classified_alarm::Yn(hit);
    if (hit) {
      raw_hit = true;
      RiskSeverity severity = RiskSeverity::WARNING;
      const auto& ego_traj = frame->ego_model().PredictedTrajectory();
      if (classified_alarm::AllowsWrongWayImminent(
              obstacle, ego_traj, ego_half_width_m, config)) {
        severity = classified_alarm::GradeTtcAndDecelProximity(
            obstacle, ego, ego_front_offset_m, grade_params);
      } else {
        double ov_m = std::numeric_limits<double>::quiet_NaN();
        double ov_ratio = std::numeric_limits<double>::quiet_NaN();
        const bool cov_ok = classified_alarm::ComputeWrongWayCurrentCoverageRatio(
            obstacle, ego_traj, ego_half_width_m, &ov_m, &ov_ratio);
        ADEBUG << "wrong-way imm capped id=" << obstacle.id
               << " upgrade=" << classified_alarm::Yn(config.upgrade_enabled)
               << " fd="
               << classified_alarm::Yn(obstacle.region.front_driving_area)
               << " cov_ok=" << classified_alarm::Yn(cov_ok)
               << " ov_m=" << ov_m << " ov_ratio=" << ov_ratio << "/"
               << config.min_imminent_overlap_ratio;
      }
      const bool confirmed =
          confirmation_.Observe(obstacle.id, required_frames);
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           severity, obstacle, best_severity, hit_obstacle)) {
        hit_obstacle = &obstacle;
        best_severity = severity;
        best_gate = gate;
        hit_id = obstacle.id;
      }
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = hit_obstacle != nullptr;
  if (alarm->active && hit_obstacle != nullptr) {
    SetOneDirectionFromRegion(alarms, *hit_obstacle);
    const RiskSeverity severity = best_severity;
    const auto contact = hit_obstacle->collision_info.contact_region;
    // Front-corner collisions use the existing forward braking response.
    // The target's current side still determines the directional HMI alarm.
    const RiskDirection direction =
        contact == CollisionContactRegion::FRONT ||
                contact == CollisionContactRegion::FRONT_LEFT ||
                contact == CollisionContactRegion::FRONT_RIGHT
            ? RiskDirection::FRONT
            : classified_alarm::DirectionFromRegion(*hit_obstacle);
    const double gap = FrontHardBrakeGapM(*hit_obstacle, ego_front_offset_m);
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::WRONG_WAY, severity, "wrong_way",
        direction, false, false, true, hit_obstacle, &ego,
        classified_alarm::OptionalRequiredEgoDecel(
            *hit_obstacle, ego, ego_front_offset_m, &grade_params),
        ego_front_offset_m, &grade_params,
        allow_non_primary_imminent_control,
        classified_alarm::MakeCollisionExtra(best_gate, hit_obstacle, gap));
  }

  {
    std::ostringstream info;
    info << "wrong-way: active=" << classified_alarm::Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " vehicle=" << vehicle_n << " nearby=" << nearby_n
         << " front=" << front_n << " hit_id=" << hit_id
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, vehicle_n, front_n, raw_hit,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
