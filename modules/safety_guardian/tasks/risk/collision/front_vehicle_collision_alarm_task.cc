/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDegToRad = M_PI / 180.0;

bool IsVehicle(const WorldModelObstacle& obstacle) {
  return obstacle.type == WorldModelObstacle::ObstacleType::VEHICLE;
}

bool InDrivingCorridor(const WorldModelObstacle& obstacle) {
  return obstacle.region.front_driving_area;
}

bool InCrossingArea(const WorldModelObstacle& obstacle) {
  return obstacle.region.left_crossing_area ||
         obstacle.region.right_crossing_area;
}

bool PassesTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  return std::isfinite(obstacle.ttc_sec) && obstacle.ttc_sec > 0.0 &&
         obstacle.ttc_sec < ttc_sec;
}

double ObstacleLongitudinalAccel(const WorldModelObstacle& obstacle) {
  return obstacle.ax * std::cos(obstacle.heading) +
         obstacle.ay * std::sin(obstacle.heading);
}

bool IsSameDirection(const WorldModelObstacle& obstacle, const EgoState& ego,
                     double max_heading_diff_deg) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.heading)) {
    return false;
  }
  const double max_diff_rad =
      std::max(0.0, max_heading_diff_deg) * kDegToRad;
  const double heading_diff = std::fabs(
      geometry::NormalizeAngle(obstacle.heading - ego.heading));
  return heading_diff <= max_diff_rad;
}

bool PassesHardBrakeProximity(const WorldModelObstacle& obstacle,
                              const FrontVehicleCollisionAlarmConfig& config) {
  const bool thw_ok = std::isfinite(obstacle.thw_sec) &&
                      obstacle.thw_sec <= config.hard_brake_thw_sec;
  const double s = obstacle.sl_coordinate.SL_s;
  const bool distance_ok = std::isfinite(s) && s > 0.0 &&
                           s <= config.hard_brake_distance_m;
  return thw_ok || distance_ok;
}

bool PassesHardBrake(const WorldModelObstacle& obstacle, const EgoState& ego,
                     const FrontVehicleCollisionAlarmConfig& config) {
  if (!IsSameDirection(obstacle, ego, config.same_direction_heading_deg)) {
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

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.front_vehicle_collision_warning;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!IsVehicle(obstacle)) {
      continue;
    }
    const bool driving_hit =
        InDrivingCorridor(obstacle) &&
        EvaluateDrivingCorridor(obstacle, ego, config);
    const bool crossing_hit =
        InCrossingArea(obstacle) && EvaluateCrossing(obstacle, config);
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
  if (alarm->active && consecutive_hit_frames_ == required_frames) {
    AINFO << "front vehicle collision warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
