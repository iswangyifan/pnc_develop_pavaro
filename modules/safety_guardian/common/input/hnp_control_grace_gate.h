/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_INPUT_HNP_CONTROL_GRACE_GATE_H_
#define SAFETY_GUARDIAN_COMMON_INPUT_HNP_CONTROL_GRACE_GATE_H_

#include <algorithm>
#include <cmath>

#include "common/input/hnp_status.h"
#include "common/input/input_snapshot.h"

namespace deepway {
namespace safety_guardian {

// Shared HNP_CONTROL evaluation gate (trajectory sanity A/B, sway Type A).
// allow_evaluate is true only after IsHnpControl and the enter grace elapses.
struct HnpControlGraceStatus {
  bool hnp_control = false;
  bool allow_evaluate = false;
  bool grace_active = false;
  double grace_remain_sec = 0.0;
  // Empty when allow_evaluate; otherwise skip_non_hnp_control /
  // skip_hnp_control_grace.
  const char* skip_info = "";
};

// Stateful across frames. Call Update once per consumer per frame with the
// same (hnp_control, now, grace); the enter timestamp latches until HNP leaves
// CONTROL.
class HnpControlGraceGate {
 public:
  void Reset() { hnp_control_since_sec_ = -1.0; }

  HnpControlGraceStatus Update(bool hnp_control, double now_sec,
                               double grace_sec) {
    HnpControlGraceStatus out;
    out.hnp_control = hnp_control;
    if (!hnp_control) {
      hnp_control_since_sec_ = -1.0;
      out.skip_info = "skip_non_hnp_control";
      return out;
    }
    if (hnp_control_since_sec_ < 0.0) {
      hnp_control_since_sec_ = now_sec;
    }
    const double grace = std::max(0.0, grace_sec);
    const double elapsed = now_sec - hnp_control_since_sec_;
    const bool in_grace = elapsed < grace;
    out.grace_active = in_grace;
    out.grace_remain_sec =
        in_grace ? std::max(0.0, grace - elapsed) : 0.0;
    if (in_grace) {
      out.skip_info = "skip_hnp_control_grace";
      return out;
    }
    out.allow_evaluate = true;
    return out;
  }

  HnpControlGraceStatus Update(const InputSnapshot& input, double now_sec,
                               double grace_sec) {
    return Update(IsHnpControl(input), now_sec, grace_sec);
  }

 private:
  // Enter time of the current HNP_CONTROL episode; negative = inactive.
  double hnp_control_since_sec_ = -1.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_INPUT_HNP_CONTROL_GRACE_GATE_H_
