/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_

#include <cstdint>
#include <unordered_map>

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
  struct EgoLaneMembershipState {
    bool is_in_ego_lane = false;
    int32_t lane_id = 0;
    uint64_t last_seen_sequence_num = 0;
  };

  void PruneEgoLaneMembership(uint64_t sequence_num);

  // Per-obstacle ego-frame CA Kalman (p, v, a) across frames.
  ObstacleAccelFilterMap accel_filters_;
  // Per-obstacle previous Frenet s for local-window projection.
  ObstacleSlWarmStartMap sl_warm_starts_;
  // Per-obstacle ego-lane state for spatial hysteresis across frames.
  std::unordered_map<uint32_t, EgoLaneMembershipState> ego_lane_membership_;
  // Per-obstacle 1 s position history in each frame's ego coordinates.
  ObstacleHistoryMap histories_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_PREDICTION_OBSTACLE_PROCESS_TASK_H_
