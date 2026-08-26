/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>

#include "common/logger.h"

namespace deepway {
namespace safety_guardian {

SideSqueezeAlarmTask::SideSqueezeAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideSqueezeAlarmTask";
}

bool SideSqueezeAlarmTask::Init() { return true; }

void SideSqueezeAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideSqueezeAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.ego_left_high_risk_area;
}

bool SideSqueezeAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.ego_right_high_risk_area;
}

bool SideSqueezeAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideSqueezeAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.side_squeeze;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.side_squeeze_object_warning;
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

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (alarm->active && consecutive_hit_frames_ == required_frames) {
    AINFO << "side squeeze object warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
