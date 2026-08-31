/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool InFrontCorridorOrFrontCollision(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return true;
  }
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

}  // namespace

WrongWayVehicleAlarmTask::WrongWayVehicleAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "WrongWayVehicleAlarmTask";
}

bool WrongWayVehicleAlarmTask::Init() { return true; }

void WrongWayVehicleAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool WrongWayVehicleAlarmTask::EvaluateWrongWay(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const WrongWayVehicleAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !InFrontCorridorOrFrontCollision(obstacle)) {
    return false;
  }
  if (classified_alarm::ObstacleSpeedMps(obstacle) < config.min_speed_mps) {
    return false;
  }
  return classified_alarm::IsOppositeDirection(obstacle, ego,
                                               config.min_heading_diff_deg);
}

bool WrongWayVehicleAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  WrongWayVehicleAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.wrong_way_vehicle;
  }

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.wrong_way_vehicle_warning;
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
    if (!EvaluateWrongWay(obstacle, ego, config)) {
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
    AINFO << "wrong-way id=" << hit_id
          << " v=" << classified_alarm::ObstacleSpeedMps(*hit)
          << " hdg_diff="
          << classified_alarm::HeadingAbsDiffDeg(*hit, ego)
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
