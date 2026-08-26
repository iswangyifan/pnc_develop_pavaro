/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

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
      !obstacle.region.front_driving_area) {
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

  const EgoState& ego = frame->ego_model().State();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateWrongWay(obstacle, ego, config)) {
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
    AINFO << "wrong-way vehicle warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
