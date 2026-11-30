/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_HISTORY_TRAJECTORY_TRACKER_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_HISTORY_TRAJECTORY_TRACKER_H_

#include <cstdint>
#include <vector>

#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Cross-frame history buffer modeled after planning LeadVehicle::
// set_history_trajectory: accumulate local-frame poses with arc-length s,
// reject move-back / jumps, and trim by retain length relative to ego.
// Lead pose / legality are resolved in WorldModelTask to match planning
// set_current_localize + IsLeadVehicleLegal.
// Self-history recovery. Disabled by default so lead history keeps its
// original behaviour. Ego callers enable it to avoid a frozen buffer that
// keeps returning an old end point while the vehicle moves.
struct HistoryRecoveryOptions {
  bool enabled = false;
  // While reversing the forward integration is invalid: keep no history.
  bool ego_reversing = false;
  // Consecutive move-back rejections are only counted above this speed.
  double moving_speed_mps = 0.5;
};

class HistoryTrajectoryTracker {
 public:
  void Clear();

  void Update(double timestamp_sec, double x, double y, double theta,
              double speed_mps, double accel_mps2, double ref_x, double ref_y,
              double ref_theta, double retain_length_m,
              double expected_speed_mps = 0.0,
              bool judge_first_segment_in_ref_frame = true,
              double min_point_spacing_m = 0.2,
              const HistoryRecoveryOptions& recovery = HistoryRecoveryOptions());

  void set_id(int32_t id) { id_ = id; }
  int32_t id() const { return id_; }
  // Cumulative count of recovery resets that actually dropped history.
  uint32_t recovery_reset_count() const { return recovery_reset_count_; }

  const std::vector<WorldModelHistoryPoint>& points() const { return points_; }

  void FillTrajectory(WorldModelHistoryTrajectory* trajectory) const;

 private:
  bool IsMoveBack(double x, double y, double ref_x, double ref_y,
                  double ref_theta,
                  bool judge_first_segment_in_ref_frame) const;
  // Returns true if the sample should not be appended as usual.
  bool HandlePositionJump(double timestamp_sec, double x, double y,
                          double theta, double speed_mps, double accel_mps2,
                          double expected_speed_mps);
  void TrimByRetainLength(double ref_x, double ref_y, double retain_length_m);
  void DedupNearZeroDs();
  void RenormalizeS();
  // Clear() that also counts when history was actually dropped.
  void RecoveryReset();

  int32_t id_ = 0;
  int jump_count_ = 0;
  int move_back_reject_count_ = 0;
  int time_rollback_count_ = 0;
  uint32_t recovery_reset_count_ = 0;
  double last_history_s_ = 0.0;
  std::vector<WorldModelHistoryPoint> points_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_HISTORY_TRAJECTORY_TRACKER_H_
