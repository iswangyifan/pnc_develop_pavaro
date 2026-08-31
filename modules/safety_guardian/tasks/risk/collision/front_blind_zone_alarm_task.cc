/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_blind_zone_alarm_task.h"

#include <algorithm>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

FrontBlindZoneAlarmTask::FrontBlindZoneAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontBlindZoneAlarmTask";
}

bool FrontBlindZoneAlarmTask::Init() { return true; }

void FrontBlindZoneAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool FrontBlindZoneAlarmTask::EvaluateBlindZone(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.front_blind_area;
}

bool FrontBlindZoneAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontBlindZoneAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.front_blind_zone;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.front_blind_zone_object_warning;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  bool raw_hit = false;
  uint32_t hit_id = 0;
  const WorldModelObstacle* hit = nullptr;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateBlindZone(obstacle)) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
    hit = &obstacle;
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
  if (hit != nullptr) {
    AINFO << "front blind zone id=" << hit_id
          << " coll="
          << classified_alarm::Yn(hit->collision_info.has_collision)
          << " contact="
          << classified_alarm::ContactRegionName(
                 hit->collision_info.contact_region)
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames
          << " active=" << classified_alarm::Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
