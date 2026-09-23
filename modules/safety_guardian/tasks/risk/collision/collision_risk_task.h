/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_COLLISION_RISK_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_COLLISION_RISK_TASK_H_

#include <memory>

#include "common/debug/collision_event_track_hold.h"
#include "tasks/risk/collision/classified_risk_task.h"
#include "tasks/risk/collision/occ_collision_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Owns the collision-risk domain while keeping each collision model isolated.
class CollisionRiskTask : public Task {
 public:
  explicit CollisionRiskTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~CollisionRiskTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  PredictionObstacleCollisionTask prediction_collision_;
  OccCollisionTask occ_collision_;
  ClassifiedRiskTask classified_risk_;
  CollisionEventTrackHold collision_event_track_hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_COLLISION_RISK_TASK_H_
