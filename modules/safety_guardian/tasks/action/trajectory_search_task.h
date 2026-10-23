/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_

#include <string>
#include <vector>

#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/types/trajectory_point.h"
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
  friend class TrajectorySearchTaskTestPeer;
  bool SelectTrajectory(Frame* frame, GuardianOutput* output);
  void UpdateSqueezeSeparationBrake(Frame& frame, bool active);
  void ClearTargetLSlewState();
  bool PrevCurrentTargetL(const SelectedTrajectory& selected,
                          double* prev_l) const;
  bool SelectInitialCurrentTargetL(const Frame& frame, double target_l,
                                   double* initial_l) const;
  double ComputeSlewedCurrentTargetL(const Frame& frame, double target_l,
                                     bool prev_valid, double prev_l) const;
  void CommitCurrentTargetL(Frame* frame, SelectedTrajectory* selected,
                            double prev_l, bool prev_valid, double current_l);
  bool RebuildSelectedPathToCurrentL(Frame* frame, SelectedTrajectory* selected,
                                     double current_l);
  bool FillHoldFromFollowedWithSlew(Frame* frame, SelectedTrajectory* selected,
                                    bool lat_search_available);

  // Entry needs current imminent evidence. A successfully tracked episode
  // keeps rolling while the shared FSM is ACTIVE, including during handback.
  struct ElkaTrigger {
    bool armed = false;
    bool continuing = false;
    std::string side;
    RiskSeverity severity = RiskSeverity::NONE;
    RiskType source_type = RiskType::UNKNOWN;
  };
  ElkaTrigger ResolveElkaTrigger(const Frame& frame);
  bool ExecuteElkaCorrection(Frame* frame, const ElkaTrigger& trigger,
                             GuardianOutput* output);
  void ResetElkaState();

  LateralEscapeQuinticStitch stitch_;
  bool elka_active_ = false;
  std::string elka_side_;

  bool current_target_valid_ = false;
  double current_target_l_m_ = 0.0;
  bool has_slew_timestamp_ = false;
  double last_slew_timestamp_sec_ = 0.0;
  bool squeeze_target_valid_ = false;
  double squeeze_brake_start_sec_ = -1.0;
  double squeeze_brake_mps2_ = 0.0;
  RiskEvidence squeeze_brake_evidence_;
  double squeeze_brake_timestamp_sec_ = -1.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
