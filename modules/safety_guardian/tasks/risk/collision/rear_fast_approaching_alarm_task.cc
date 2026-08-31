/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"

#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kMinClosingForTtcMps = 0.5;
constexpr double kCollisionUnsetSentinel = 1.0e8;

bool HasRearBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::REAR ||
         region == CollisionContactRegion::REAR_LEFT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

bool PassesCollisionTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const double ttc = obstacle.collision_info.ttc_sec;
  return std::isfinite(ttc) && ttc >= 0.0 && ttc < kCollisionUnsetSentinel &&
         ttc < ttc_sec;
}

}  // namespace

RearFastApproachingAlarmTask::RearFastApproachingAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "RearFastApproachingAlarmTask";
}

bool RearFastApproachingAlarmTask::Init() { return true; }

void RearFastApproachingAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool RearFastApproachingAlarmTask::EvaluateRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const RearFastApproachingAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  const bool in_rear =
      obstacle.region.ego_rear_area || HasRearBodyCollision(obstacle);
  if (!in_rear) {
    return false;
  }
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (HasRearBodyCollision(obstacle) &&
      PassesCollisionTtc(obstacle, config.ttc_sec)) {
    return true;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || obstacle.vel_x_rel <= 0.0) {
    return false;
  }
  if (obstacle.vel_x_rel >= config.min_closing_speed_mps) {
    return true;
  }
  const double gap_m = -obstacle.sl_coordinate.SL_s;
  if (!(std::isfinite(gap_m) && gap_m > 0.0 &&
        obstacle.vel_x_rel >= kMinClosingForTtcMps)) {
    return false;
  }
  return (gap_m / obstacle.vel_x_rel) < config.ttc_sec;
}

bool RearFastApproachingAlarmTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  RearFastApproachingAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config =
        injector_->internal()->config().classified_risk.rear_fast_approaching;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.rear_fast_approaching_vehicle_warning;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  const EgoState& ego = frame->ego_model().PlanningFrameState();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  const WorldModelObstacle* hit = nullptr;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateRear(obstacle, ego, config)) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
    hit = &obstacle;
    break;
  }

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (hit != nullptr) {
    AINFO << "rear approaching id=" << hit_id
          << " rear=" << classified_alarm::Yn(hit->region.ego_rear_area)
          << " vx_rel=" << hit->vel_x_rel << " s=" << hit->sl_coordinate.SL_s
          << " coll="
          << classified_alarm::Yn(hit->collision_info.has_collision)
          << " contact="
          << classified_alarm::ContactRegionName(
                 hit->collision_info.contact_region)
          << " ttc_c=" << hit->collision_info.ttc_sec
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames
          << " active=" << classified_alarm::Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
