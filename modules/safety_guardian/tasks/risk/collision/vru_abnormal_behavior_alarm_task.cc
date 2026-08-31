/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/vru_abnormal_behavior_alarm_task.h"

#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

VruAbnormalBehaviorAlarmTask::VruAbnormalBehaviorAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "VruAbnormalBehaviorAlarmTask";
}

bool VruAbnormalBehaviorAlarmTask::Init() { return true; }

void VruAbnormalBehaviorAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool VruAbnormalBehaviorAlarmTask::EvaluateAbnormal(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const VruAbnormalBehaviorAlarmConfig& config) const {
  if (!classified_alarm::IsVru(obstacle) ||
      !(classified_alarm::InVruNeighborhood(obstacle) ||
        obstacle.collision_info.has_collision)) {
    return false;
  }
  const bool darting = std::isfinite(obstacle.vel_y_rel) &&
                       std::fabs(obstacle.vel_y_rel) >= config.min_lat_speed_mps;
  const bool against_traffic =
      obstacle.region.front_driving_area &&
      classified_alarm::IsOppositeDirection(obstacle, ego,
                                            config.opposite_heading_deg);
  return darting || against_traffic;
}

bool VruAbnormalBehaviorAlarmTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  VruAbnormalBehaviorAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config =
        injector_->internal()->config().classified_risk.vru_abnormal_behavior;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.vru_abnormal_behavior_warning;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  const EgoState& ego = frame->ego_model().PlanningFrameState();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  const WorldModelObstacle* hit = nullptr;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateAbnormal(obstacle, ego, config)) {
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
    const bool darting =
        std::isfinite(hit->vel_y_rel) &&
        std::fabs(hit->vel_y_rel) >= config.min_lat_speed_mps;
    const bool against_traffic =
        hit->region.front_driving_area &&
        classified_alarm::IsOppositeDirection(*hit, ego,
                                              config.opposite_heading_deg);
    AINFO << "vru abnormal id=" << hit_id << " vy_rel=" << hit->vel_y_rel
          << " dart=" << classified_alarm::Yn(darting)
          << " against=" << classified_alarm::Yn(against_traffic)
          << " coll="
          << classified_alarm::Yn(hit->collision_info.has_collision)
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames
          << " active=" << classified_alarm::Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
