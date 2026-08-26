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
  if (!classified_alarm::IsVehicle(obstacle) ||
      !obstacle.region.ego_rear_area) {
    return false;
  }
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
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

  const EgoState& ego = frame->ego_model().State();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateRear(obstacle, ego, config)) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
    break;
  }

  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, classified_alarm::RequiredFrames(config.consecutive_frames),
      &consecutive_hit_frames_);
  if (alarm->active && consecutive_hit_frames_ ==
                           classified_alarm::RequiredFrames(
                               config.consecutive_frames)) {
    AINFO << "rear fast approaching warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
