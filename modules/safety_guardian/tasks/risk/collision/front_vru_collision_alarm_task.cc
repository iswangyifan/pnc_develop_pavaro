/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vru_collision_alarm_task.h"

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
    default:
      return "OTHER";
  }
}

const char* Yn(bool value) { return value ? "Y" : "N"; }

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
    if (region == CollisionContactRegion::LEFT ||
        region == CollisionContactRegion::RIGHT) {
      return true;
    }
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
                              const FrontVruCollisionAlarmConfig& config) {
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
                     const FrontVruCollisionAlarmConfig& config) {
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

FrontVruCollisionAlarmTask::FrontVruCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVruCollisionAlarmTask";
}

bool FrontVruCollisionAlarmTask::Init() { return true; }

void FrontVruCollisionAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool FrontVruCollisionAlarmTask::EvaluateDrivingCorridor(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const FrontVruCollisionAlarmConfig& config) const {
  return PassesTtc(obstacle, config.ttc_sec) ||
         PassesHardBrake(obstacle, ego, config);
}

bool FrontVruCollisionAlarmTask::EvaluateCrossing(
    const WorldModelObstacle& obstacle,
    const FrontVruCollisionAlarmConfig& config) const {
  return PassesTtc(obstacle, config.ttc_sec);
}

bool FrontVruCollisionAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVruCollisionAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.front_vru_collision;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.front_vru_collision_warning;
  alarm->active = false;

  if (!config.enabled) {
    if (consecutive_hit_frames_ > 0) {
      AINFO << "front vru collision warning disabled, reset consecutive_frames="
            << consecutive_hit_frames_;
    }
    consecutive_hit_frames_ = 0;
    return true;
  }

  const EgoState& ego = frame->ego_model().PlanningFrameState();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  bool saw_region_vru = false;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    const bool in_corridor = InDrivingCorridor(obstacle);
    const bool in_crossing = InCrossingArea(obstacle);
    if (!in_corridor && !in_crossing) {
      continue;
    }
    saw_region_vru = true;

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

    AINFO << "front vru candidate id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " corridor=" << Yn(in_corridor)
          << " cross_L=" << Yn(obstacle.region.left_crossing_area)
          << " cross_R=" << Yn(obstacle.region.right_crossing_area)
          << " coll=" << Yn(obstacle.collision_info.has_collision)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " body=" << obstacle.collision_info.contact_body
          << " ttc=" << EffectiveTtcSec(obstacle) << "/" << config.ttc_sec
          << " ttc_ok=" << Yn(ttc_ok)
          << " thw=" << obstacle.thw_sec << "/" << config.hard_brake_thw_sec
          << " s=" << obstacle.sl_coordinate.SL_s << "/"
          << config.hard_brake_distance_m
          << " path_s=" << obstacle.collision_info.path_s
          << " a_lon=" << a_lon << "/" << config.hard_brake_accel_mps2
          << " same_dir=" << Yn(same_dir)
          << " accel_ok=" << Yn(accel_ok)
          << " near=" << Yn(proximity_ok)
          << " hard_brake=" << Yn(hard_brake_ok)
          << " driving_hit=" << Yn(driving_hit)
          << " crossing_hit=" << Yn(crossing_hit);

    if (!driving_hit && !crossing_hit) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
    break;
  }

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (saw_region_vru || alarm->active) {
    AINFO << "front vru collision raw_hit=" << Yn(raw_hit)
          << " target_id=" << hit_id
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames << " active=" << Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
