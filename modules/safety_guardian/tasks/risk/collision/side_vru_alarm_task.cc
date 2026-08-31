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
  if (!classified_alarm::IsVru(obstacle)) {
    return false;
  }
  if (classified_alarm::InSideArea(obstacle, true)) {
    return true;
  }
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool SideVruAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVru(obstacle)) {
    return false;
  }
  if (classified_alarm::InSideArea(obstacle, false)) {
    return true;
  }
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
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
  const WorldModelObstacle* hit = nullptr;
  bool left_hit = false;
  bool right_hit = false;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    left_hit = EvaluateLeft(obstacle);
    right_hit = EvaluateRight(obstacle);
    if (!left_hit && !right_hit) {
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
    AINFO << "side vru id=" << hit_id
          << " L=" << classified_alarm::Yn(left_hit)
          << " R=" << classified_alarm::Yn(right_hit)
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
