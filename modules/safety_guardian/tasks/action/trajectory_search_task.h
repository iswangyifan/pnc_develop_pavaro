/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_

#include <string>
#include <vector>

#include "common/risk/risk_common.h"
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
  void UpdateSqueezeSeparationBrake(const Frame& frame, bool active);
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

  // Debounced ELKA trigger.  `armed` is true while the EGO_ROAD_DEPARTURE
  // evidence is at/above elka.min_severity OR within the
  // elka.evidence_hold_sec window after the last such evidence.  The payload
  // fields carry the trigger details (from the current frame, or the cached
  // ones while holding) so the correction can still be built when the raw
  // evidence has momentarily dipped below the threshold.
  struct ElkaTrigger {
    bool armed = false;
    std::string side;
    RiskSeverity severity = RiskSeverity::NONE;
    RiskType source_type = RiskType::UNKNOWN;
    bool has_predicted_ttc = false;
    double predicted_ttc_sec = 0.0;
  };
  // Resolve the (debounced) ELKA trigger and refresh the hold state.
  ElkaTrigger ResolveElkaTrigger(const Frame& frame);

  // ELKA (Emergency Lane Keeping Assist): gentle correction back to lane
  // centerline using existing EGO_ROAD_DEPARTURE evidence only.
  // No speed gate, no turn-signal gate.
  bool ExecuteElkaCorrection(Frame* frame, const ElkaTrigger& trigger,
                             GuardianOutput* output);
  // Resolve the reference path ELKA corrects towards.  Preferred source is
  // the EM lane centreline; when it is unavailable and
  // elka.centerline_fallback is enabled, fall back to the LEAD reference
  // line and then to the planning path instead of surrendering (which would
  // hand control back to SearchFSM and let it steer toward the road edge).
  // All sources are in the EGO VEHICLE frame.  `source_name` receives the
  // chosen source for debug / logging.
  bool ResolveElkaReferencePath(const Frame& frame,
                                std::vector<WorldModelTrajectoryPoint>* path,
                                std::string* source_name) const;
  // Advance the slew-limited lateral-offset command with a trapezoidal
  // (rate + acceleration limited) profile: the command starts at the current
  // ego lateral offset w.r.t. the LANE CENTERLINE on activation and moves
  // toward elka.target_l_offset_m. Returns the new commanded lateral offset.
  // `ego_l` / `ego_l_valid` must be the centerline-relative lateral offset
  // (positive = ego left of centerline), not free_l.ego_l_m.
  double AdvanceElkaTargetL(const Frame& frame, double ego_l,
                            bool ego_l_valid);
  // Clear all ELKA runtime state (activation flags, slew command, timers).
  void ResetElkaState();

  LateralEscapeQuinticStitch stitch_;

  // ── ELKA runtime state ──
  bool elka_active_ = false;
  // Activation bookkeeping for the elka.max_active_sec timeout.
  bool elka_start_valid_ = false;
  double elka_start_timestamp_sec_ = 0.0;
  // Timestamp bookkeeping for the slew dt (target_l_slew / accel limit).
  bool elka_has_last_timestamp_ = false;
  double elka_last_timestamp_sec_ = 0.0;
  // Slew-limited lateral-offset command (Frenet l). Starts at ego_l on
  // activation and moves toward elka.target_l_offset_m.
  bool elka_target_l_valid_ = false;
  double elka_target_l_m_ = 0.0;
  // Lateral slew velocity (m/s), used to enforce elka.max_lateral_accel_mps2.
  double elka_slew_rate_mps_ = 0.0;
  // Signature of the reference path the slew command was seeded against.
  // The command is a per-activation quantity measured against one reference;
  // if the resolved reference changes (source switch, or a different EM lane
  // selected) the command must be re-seeded from the new ego_l, otherwise an
  // offset measured against the old reference is applied on the wrong side of
  // the new one (path built toward/over the road edge).
  bool elka_ref_valid_ = false;
  std::string elka_ref_source_;
  double elka_ref_first_x_ = 0.0;
  double elka_ref_first_y_ = 0.0;
  // Trigger debounce state (elka.evidence_hold_sec): wall-clock deadline until
  // which ELKA stays armed after the last qualifying road-departure evidence,
  // plus the payload cached from that frame.
  bool elka_hold_valid_ = false;
  double elka_hold_until_sec_ = 0.0;
  ElkaTrigger elka_hold_trigger_;

  bool current_target_valid_ = false;
  double current_target_l_m_ = 0.0;
  bool has_slew_timestamp_ = false;
  double last_slew_timestamp_sec_ = 0.0;
  bool squeeze_target_valid_ = false;
  uint32_t squeeze_target_id_ = 0;
  int squeeze_separated_frames_ = 0;
  double squeeze_brake_mps2_ = 0.0;
  double squeeze_brake_timestamp_sec_ = -1.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_SEARCH_TASK_H_
