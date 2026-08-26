/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_vru_alarm_task.h"

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

SideVruAlarmTask::SideVruAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideVruAlarmTask";
}

bool SideVruAlarmTask::Init() { return true; }

void SideVruAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideVruAlarmTask::EvaluateLeft(const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVru(obstacle) &&
         classified_alarm::InSideArea(obstacle, true);
}

bool SideVruAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return classified_alarm::IsVru(obstacle) &&
         classified_alarm::InSideArea(obstacle, false);
}

bool SideVruAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideVruAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.side_vru;
  }

  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.side_vru_warning;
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
    AINFO << "side vru warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
