/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_

#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PredictionObstacleProcessTask : public Task {
 public:
  explicit PredictionObstacleProcessTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  // Per-obstacle ego-frame CA Kalman (p, v, a) across frames.
  ObstacleAccelFilterMap accel_filters_;
  // Per-obstacle previous Frenet s for local-window projection.
  ObstacleSlWarmStartMap sl_warm_starts_;
  // Per-obstacle 1 s position history in each frame's ego coordinates.
  ObstacleHistoryMap histories_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_
