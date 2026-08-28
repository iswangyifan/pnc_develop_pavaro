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
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return classified_alarm::InCutInArea(obstacle, true) ||
         (obstacle.collision_info.has_collision &&
          obstacle.collision_info.contact_region ==
              CollisionContactRegion::FRONT_LEFT);
}

bool PotentialCutInAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return classified_alarm::InCutInArea(obstacle, false) ||
         (obstacle.collision_info.has_collision &&
          obstacle.collision_info.contact_region ==
              CollisionContactRegion::FRONT_RIGHT);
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
    AINFO << "cut-in id=" << hit_id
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
