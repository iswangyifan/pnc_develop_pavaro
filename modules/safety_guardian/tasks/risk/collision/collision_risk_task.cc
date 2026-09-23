/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/collision_risk_task.h"

namespace deepway {
namespace safety_guardian {

CollisionRiskTask::CollisionRiskTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector),
      prediction_collision_(injector),
      occ_collision_(injector),
      classified_risk_(injector) {
  name_ = "CollisionRiskTask";
}

bool CollisionRiskTask::Init() {
  return prediction_collision_.Init() && occ_collision_.Init() &&
         classified_risk_.Init();
}

void CollisionRiskTask::Reset() {
  prediction_collision_.Reset();
  occ_collision_.Reset();
  classified_risk_.Reset();
  collision_event_track_hold_.Reset();
}

bool CollisionRiskTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  if (!prediction_collision_.Execute(frame, output) ||
      !occ_collision_.Execute(frame, output)) {
    return false;
  }
  collision_event_track_hold_.Update(
      frame->timestamp_sec(),
      &frame->mutable_collision_event_debug()->events);
  return classified_risk_.Execute(frame, output);
}

}  // namespace safety_guardian
}  // namespace deepway
