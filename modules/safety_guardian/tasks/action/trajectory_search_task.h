/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_

#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class TrajectorySearchTask : public Task {
 public:
  explicit TrajectorySearchTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void ClearTargetLSlewState();
  bool PrevCurrentTargetL(const SelectedTrajectory& selected,
                          double* prev_l) const;
  double ComputeSlewedCurrentTargetL(const Frame& frame, double target_l,
                                     bool prev_valid, double prev_l) const;
  void CommitCurrentTargetL(Frame* frame, SelectedTrajectory* selected,
                            double prev_l, bool prev_valid, double current_l);
  bool RebuildSelectedPathToCurrentL(Frame* frame, SelectedTrajectory* selected,
                                     double current_l);
  bool FillHoldFromFollowedWithSlew(Frame* frame, SelectedTrajectory* selected,
                                    bool lat_search_available);

  LateralEscapeQuinticStitch stitch_;
  bool current_target_valid_ = false;
  double current_target_l_m_ = 0.0;
  bool has_slew_timestamp_ = false;
  double last_slew_timestamp_sec_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
