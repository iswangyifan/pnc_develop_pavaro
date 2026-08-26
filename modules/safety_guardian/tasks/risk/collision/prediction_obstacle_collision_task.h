/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_PREDICTION_OBSTACLE_COLLISION_TASK_H_
#define SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_PREDICTION_OBSTACLE_COLLISION_TASK_H_

#include <memory>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PredictionObstacleCollisionTask : public Task {
 public:
  explicit PredictionObstacleCollisionTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PredictionObstacleCollisionTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_PREDICTION_OBSTACLE_COLLISION_TASK_H_
