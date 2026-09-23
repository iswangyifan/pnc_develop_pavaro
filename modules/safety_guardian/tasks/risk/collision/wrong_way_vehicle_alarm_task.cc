/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

#include <cmath>
#include <sstream>
#include <string>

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

bool PassesPredictedIntercept(const WorldModelObstacle& obstacle,
                              double ttc_sec, double ego_half_width_m) {
  if (PassesCollisionTtc(obstacle, ttc_sec)) {
    return true;
  }
  return classified_alarm::PassesObstacleSoftTtc(obstacle, ttc_sec) &&
         classified_alarm::PassesCrossingLateralArrival(obstacle,
                                                        ego_half_width_m);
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
                    region.left_crossing_area || region.left_front_cut_in_area;
  const bool right = region.ego_right_high_risk_area || region.ego_right_area ||
                     region.right_crossing_area ||
                     region.right_front_cut_in_area;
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

void WrongWayVehicleAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool WrongWayVehicleAlarmTask::EvaluateWrongWay(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const WrongWayVehicleAlarmConfig& config,
    double ego_half_width_m) const {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !InFrontCorridorOrFrontCollision(obstacle)) {
    return false;
  }
  if (classified_alarm::ObstacleSpeedMps(obstacle) < config.min_speed_mps) {
    return false;
  }
  if (!classified_alarm::IsOppositeDirection(obstacle, ego,
                                             config.min_heading_diff_deg)) {
    return false;
  }
  // Speed already ≥ min_speed_mps, so is_static is ignored: a moving
  // oncoming vehicle must still intercept within ttc_sec.
  return PassesPredictedIntercept(obstacle, config.ttc_sec, ego_half_width_m);
}

bool WrongWayVehicleAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  WrongWayVehicleAlarmConfig config;
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.wrong_way_vehicle;
    ego_half_width_m = root.ego_region_map.ego_half_width_m;
    ego_front_offset_m = root.ego_region_map.ego_front_offset_m;
    if (ego_front_offset_m <= 0.0) {
      ego_front_offset_m =
          root.prediction_obstacle_collision.ego_front_offset_m;
    }
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->wrong_way_veh_warn;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "wrong-way enabled=N miss=disabled";
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  bool raw_hit = false;
  const WorldModelObstacle* hit_obstacle = nullptr;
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
    const bool opposite = classified_alarm::IsOppositeDirection(
        obstacle, ego, config.min_heading_diff_deg);
    const bool collision_ttc_ok =
        PassesCollisionTtc(obstacle, config.ttc_sec);
    const bool soft_ttc_ok =
        classified_alarm::PassesObstacleSoftTtc(obstacle, config.ttc_sec);
    const bool lat_arrival_ok =
        classified_alarm::PassesCrossingLateralArrival(obstacle,
                                                       ego_half_width_m);
    const bool hit =
        EvaluateWrongWay(obstacle, ego, config, ego_half_width_m);

    const char* gate = "none";
    if (hit) {
      gate = collision_ttc_ok ? "wrong_way_coll" : "wrong_way_soft";
    } else if (!in_front) {
      gate = "not_front";
    } else if (!speed_ok) {
      gate = "slow";
    } else if (!opposite) {
      gate = "not_opp";
    } else if (!collision_ttc_ok && !soft_ttc_ok) {
      gate = "soft_ttc";
    } else if (!collision_ttc_ok && !lat_arrival_ok) {
      gate = "lat_miss";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "wrong-way cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " static=" << classified_alarm::Yn(obstacle.is_static)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " l_dot=" << obstacle.sl_coordinate.SL_l_dot
          << " v=" << speed << "/" << config.min_speed_mps
          << " hd=" << hd_deg << "/" << config.min_heading_diff_deg
          << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
          << " coll="
          << classified_alarm::Yn(obstacle.collision_info.has_collision)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " ttc=" << obstacle.ttc_sec << "/" << config.ttc_sec
          << " coll_ttc=" << classified_alarm::Yn(collision_ttc_ok)
          << " soft_ok=" << classified_alarm::Yn(soft_ttc_ok)
          << " lat_ok=" << classified_alarm::Yn(lat_arrival_ok)
          << " opp=" << classified_alarm::Yn(opposite)
          << " gate=" << gate << " hit=" << classified_alarm::Yn(hit);
    if (hit && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
      hit_obstacle = &obstacle;
    }
  }

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (alarm->active && hit_obstacle != nullptr) {
    SetOneDirectionFromRegion(alarms, *hit_obstacle);
    const RiskSeverity severity = classified_alarm::GradeTtcAndDecelProximity(
        *hit_obstacle, ego, ego_front_offset_m,
        classified_alarm::MakeTtcAndDecelProximityParams(config));
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::WRONG_WAY, severity, "wrong_way",
        classified_alarm::DirectionFromRegion(*hit_obstacle), false, false,
        true, hit_obstacle, &ego,
        classified_alarm::OptionalRequiredEgoDecel(
            *hit_obstacle, ego, ego_front_offset_m));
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
