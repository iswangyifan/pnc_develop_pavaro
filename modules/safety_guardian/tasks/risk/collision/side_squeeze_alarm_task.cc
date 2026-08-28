/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

}  // namespace

SideSqueezeAlarmTask::SideSqueezeAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideSqueezeAlarmTask";
}

bool SideSqueezeAlarmTask::Init() { return true; }

void SideSqueezeAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideSqueezeAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.ego_left_high_risk_area ||
         HasLeftBodyCollision(obstacle);
}

bool SideSqueezeAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.ego_right_high_risk_area ||
         HasRightBodyCollision(obstacle);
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

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (hit != nullptr) {
    AINFO << "side squeeze id=" << hit_id
          << " L_hr=" << classified_alarm::Yn(left_hit)
          << " R_hr=" << classified_alarm::Yn(right_hit)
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
