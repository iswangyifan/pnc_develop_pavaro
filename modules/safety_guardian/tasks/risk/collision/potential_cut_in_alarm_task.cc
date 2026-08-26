/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/potential_cut_in_alarm_task.h"

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

PotentialCutInAlarmTask::PotentialCutInAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PotentialCutInAlarmTask";
}

bool PotentialCutInAlarmTask::Init() { return true; }

void PotentialCutInAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool PotentialCutInAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVehicle(obstacle) &&
         classified_alarm::InCutInArea(obstacle, true);
}

bool PotentialCutInAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVehicle(obstacle) &&
         classified_alarm::InCutInArea(obstacle, false);
}

bool PotentialCutInAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  PotentialCutInAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.potential_cut_in;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.potential_cut_in_warning;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  bool raw_hit = false;
  uint32_t hit_id = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateLeft(obstacle) && !EvaluateRight(obstacle)) {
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
    AINFO << "potential cut-in warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
