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
        (classified_alarm::InVruNeighborhood(obstacle) ||
         obstacle.collision_info.has_collision)) {
      ++vru_count;
    }
  }
  const std::size_t min_count = std::max<std::size_t>(1, config.min_count);
  const bool raw_hit = vru_count >= min_count;
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (raw_hit) {
    AINFO << "multiple vru count=" << vru_count << "/" << min_count
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames
          << " active=" << classified_alarm::Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
