/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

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

const char* Yn(bool value) { return value ? "Y" : "N"; }

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vehicle_n, std::size_t region_n, bool raw_hit,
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
  if (region_n == 0) {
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

bool CollisionValueSet(double value) {
  return std::isfinite(value) && value < kCollisionUnsetSentinel;
}

double EffectiveTtcSec(const WorldModelObstacle& obstacle) {
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && CollisionValueSet(collision.ttc_sec)) {
    return collision.ttc_sec;
  }
  return obstacle.ttc_sec;
}

bool PassesTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const double ttc = EffectiveTtcSec(obstacle);
  return std::isfinite(ttc) && ttc >= 0.0 && ttc < ttc_sec;
}

bool InDrivingCorridor(const WorldModelObstacle& obstacle) {
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    if (region == CollisionContactRegion::FRONT ||
        region == CollisionContactRegion::FRONT_LEFT ||
        region == CollisionContactRegion::FRONT_RIGHT) {
      return true;
    }
    if (region == CollisionContactRegion::REAR ||
        region == CollisionContactRegion::REAR_LEFT ||
        region == CollisionContactRegion::REAR_RIGHT ||
        region == CollisionContactRegion::LEFT ||
        region == CollisionContactRegion::RIGHT) {
      return false;
    }
  }
  return obstacle.region.front_driving_area;
}

bool InCrossingArea(const WorldModelObstacle& obstacle) {
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    // LEFT/RIGHT body overlap is side squeeze / overtake, not a front crossing.
    // Crossing uses the forward funnel polygons only.
    if (region == CollisionContactRegion::FRONT ||
        region == CollisionContactRegion::FRONT_LEFT ||
        region == CollisionContactRegion::FRONT_RIGHT ||
        region == CollisionContactRegion::REAR ||
        region == CollisionContactRegion::REAR_LEFT ||
        region == CollisionContactRegion::REAR_RIGHT) {
      return false;
    }
  }
  return obstacle.region.left_crossing_area ||
         obstacle.region.right_crossing_area;
}

bool PassesHardBrakeProximity(const WorldModelObstacle& obstacle,
                              const FrontVehicleCollisionAlarmConfig& config) {
  const bool thw_ok = std::isfinite(obstacle.thw_sec) &&
                      obstacle.thw_sec <= config.hard_brake_thw_sec;
  const double s = obstacle.sl_coordinate.SL_s;
  bool distance_ok =
      std::isfinite(s) && s > 0.0 && s <= config.hard_brake_distance_m;
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && CollisionValueSet(collision.path_s)) {
    distance_ok = distance_ok || (collision.path_s >= 0.0 &&
                                  collision.path_s <= config.hard_brake_distance_m);
  }
  return thw_ok || distance_ok;
}

double ObstacleLongitudinalAccel(const WorldModelObstacle& obstacle) {
  return obstacle.ax * std::cos(obstacle.heading) +
         obstacle.ay * std::sin(obstacle.heading);
}

bool PassesHardBrake(const WorldModelObstacle& obstacle, const EgoState& ego,
                     const FrontVehicleCollisionAlarmConfig& config) {
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  const double a_lon = ObstacleLongitudinalAccel(obstacle);
  if (!std::isfinite(a_lon) || a_lon >= config.hard_brake_accel_mps2) {
    return false;
  }
  return PassesHardBrakeProximity(obstacle, config);
}

}  // namespace

FrontVehicleCollisionAlarmTask::FrontVehicleCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVehicleCollisionAlarmTask";
}

bool FrontVehicleCollisionAlarmTask::Init() { return true; }

void FrontVehicleCollisionAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool FrontVehicleCollisionAlarmTask::EvaluateDrivingCorridor(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const FrontVehicleCollisionAlarmConfig& config) const {
  return PassesTtc(obstacle, config.ttc_sec) ||
         PassesHardBrake(obstacle, ego, config);
}

bool FrontVehicleCollisionAlarmTask::EvaluateCrossing(
    const WorldModelObstacle& obstacle,
    const FrontVehicleCollisionAlarmConfig& config) const {
  return PassesTtc(obstacle, config.ttc_sec);
}

bool FrontVehicleCollisionAlarmTask::Execute(Frame* frame,
                                             GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVehicleCollisionAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.front_vehicle_collision;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_veh_collision_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "front vehicle collision enabled=N miss=disabled";
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t vehicle_n = 0;
  std::size_t region_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    ++vehicle_n;
    const bool in_corridor = InDrivingCorridor(obstacle);
    const bool in_crossing = InCrossingArea(obstacle);
    if (in_corridor || in_crossing) {
      ++region_n;
    }
    if (!in_corridor && !in_crossing) {
      continue;
    }

    const bool ttc_ok = PassesTtc(obstacle, config.ttc_sec);
    const bool same_dir = classified_alarm::IsSameDirection(
        obstacle, ego, config.same_direction_heading_deg);
    const double a_lon = ObstacleLongitudinalAccel(obstacle);
    const bool accel_ok =
        std::isfinite(a_lon) && a_lon < config.hard_brake_accel_mps2;
    const bool proximity_ok = PassesHardBrakeProximity(obstacle, config);
    const bool hard_brake_ok = PassesHardBrake(obstacle, ego, config);
    const bool driving_hit =
        in_corridor && EvaluateDrivingCorridor(obstacle, ego, config);
    const bool crossing_hit =
        in_crossing && EvaluateCrossing(obstacle, config);
    const bool hit = driving_hit || crossing_hit;

    const char* gate = "none";
    if (driving_hit) {
      gate = ttc_ok ? "corridor_ttc" : "corridor_brake";
    } else if (crossing_hit) {
      gate = "crossing_ttc";
    } else if (in_crossing && !ttc_ok) {
      gate = "cross_ttc";
    } else if (!same_dir) {
      gate = "not_same_dir";
    } else if (!accel_ok) {
      gate = "accel";
    } else if (!proximity_ok) {
      gate = "far";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "front vehicle cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " corridor=" << Yn(in_corridor)
          << " cross_L=" << Yn(obstacle.region.left_crossing_area)
          << " cross_R=" << Yn(obstacle.region.right_crossing_area)
          << " coll=" << Yn(obstacle.collision_info.has_collision)
          << " ev=" << Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " body=" << obstacle.collision_info.contact_body
          << " ttc=" << EffectiveTtcSec(obstacle) << "/" << config.ttc_sec
          << " ttc_ok=" << Yn(ttc_ok)
          << " thw=" << obstacle.thw_sec << "/" << config.hard_brake_thw_sec
          << " path_s=" << obstacle.collision_info.path_s
          << " a_lon=" << a_lon << "/" << config.hard_brake_accel_mps2
          << " same_dir=" << Yn(same_dir)
          << " accel_ok=" << Yn(accel_ok)
          << " near=" << Yn(proximity_ok)
          << " hard_brake=" << Yn(hard_brake_ok)
          << " driving_hit=" << Yn(driving_hit)
          << " crossing_hit=" << Yn(crossing_hit)
          << " gate=" << gate << " hit=" << Yn(hit);
    if (hit && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
    }
  }

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (alarm->active) {
    alarms->front_warn.active = true;
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::FRONT_VEHICLE, "front_vehicle_collision",
        RiskDirection::FRONT, false, false, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }
  AINFO << "front vehicle collision: active=" << Yn(alarm->active)
        << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " vehicle=" << vehicle_n
        << " region=" << region_n << " hit_id=" << hit_id
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, vehicle_n, region_n, raw_hit,
                      alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
