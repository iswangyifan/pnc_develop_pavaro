/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/multiple_vru_alarm_task.h"

#include <algorithm>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

MultipleVruAlarmTask::MultipleVruAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "MultipleVruAlarmTask";
}

bool MultipleVruAlarmTask::Init() { return true; }

void MultipleVruAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool MultipleVruAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  MultipleVruAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.multiple_vru;
  }

  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.multiple_vru_warning;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  std::size_t vru_count = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (classified_alarm::IsVru(obstacle) &&
        classified_alarm::InVruNeighborhood(obstacle)) {
      ++vru_count;
    }
  }
  const bool raw_hit = vru_count >= std::max<std::size_t>(1, config.min_count);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, classified_alarm::RequiredFrames(config.consecutive_frames),
      &consecutive_hit_frames_);
  if (alarm->active && consecutive_hit_frames_ ==
                           classified_alarm::RequiredFrames(
                               config.consecutive_frames)) {
    AINFO << "multiple vru warning active count=" << vru_count
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
