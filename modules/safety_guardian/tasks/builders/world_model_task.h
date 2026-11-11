/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_

#include <map>
#include <utility>
#include <vector>

#include "common/ego/trailer_signal_resolver.h"
#include "common/input/measurement_alignment.h"
#include "common/world/history_trajectory_tracker.h"
#include "common/world/lane_topology.h"
#include "common/world/world_model.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Debug only: shift every road-boundary line along its normal toward the ego
// side by the per-side offset (positive narrows the road). Point boundary
// types are kept; the line source gets a "+debug_offset" suffix.
void OffsetRoadBoundaryLines(double left_offset_m, double right_offset_m,
                             WorldModel* world_model);

class WorldModelTask : public Task {
 public:
  explicit WorldModelTask(const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void AlignInputSnapshots(Frame* frame);
  MeasurementPoseHistory pose_history_;
  void UpdateEgoHistoryPath(Frame* frame, WorldModel* world_model);
  void UpdateLeadHistoryPath(Frame* frame, WorldModel* world_model);
  void UpdateLaneTopology(Frame* frame, WorldModel* world_model);

  struct LaneTopologyHistoryEntry {
    WorldModelLaneTopology topology;
    double last_seen_sec = 0.0;
  };

  using LaneTopologyKey = std::pair<int32_t, int32_t>;

  HistoryTrajectoryTracker ego_history_tracker_;
  HistoryTrajectoryTracker lead_history_tracker_;
  std::map<LaneTopologyKey, LaneTopologyHistoryEntry>
      lane_topology_history_;
  TrailerAngleStickyState trailer_angle_sticky_;

  // Last real guardrail OCC, in that observation's ego coordinates.
  // Up to two consecutive missing frames reuse it after a pose transform.
  // Reuse is not a new observation; a third missing frame drops it.
  struct OccGuardrailHold {
    bool valid = false;
    int missing_frames = 0;
    EgoState pose;
    std::vector<WorldModelOccPolygon> polygons;
  };
  OccGuardrailHold occ_guardrail_hold_;
  void HoldMissingOccGuardrail(const EgoState& ego, WorldModel* world_model);
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_
