/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/dynamics_issue_hold.h"

#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

bool InHoldWindow(double timestamp_sec, double last_sec, bool has_last,
                  double hold_sec) {
  if (!has_last || hold_sec <= 0.0 || !std::isfinite(timestamp_sec) ||
      !std::isfinite(last_sec)) {
    return false;
  }
  const double elapsed_sec = timestamp_sec - last_sec;
  return elapsed_sec >= 0.0 && elapsed_sec < hold_sec;
}

}  // namespace

void DynamicsIssueHold::Reset() {
  last_triggered_ = DynamicsMonitorCheckResult{};
  last_trigger_sec_ = 0.0;
  has_last_ = false;
  last_warning_sec_ = 0.0;
  has_warning_ = false;
}

DynamicsMonitorCheckResult DynamicsIssueHold::Apply(
    const DynamicsMonitorCheckResult& raw, double timestamp_sec,
    double hold_sec) {
  DynamicsMonitorCheckResult result = raw;
  if (raw.triggered) {
    last_triggered_ = raw;
    last_trigger_sec_ = timestamp_sec;
    has_last_ = true;
  } else if (InHoldWindow(timestamp_sec, last_trigger_sec_, has_last_,
                          hold_sec)) {
    result.triggered = true;
    result.code = last_triggered_.code;
    result.target_id = last_triggered_.target_id;
    result.reason = last_triggered_.reason;
    result.metric_name = last_triggered_.metric_name;
    result.metric = last_triggered_.metric;
    result.metric_unit = last_triggered_.metric_unit;
    result.duration_sec = last_triggered_.duration_sec;
  } else {
    has_last_ = false;
  }

  if (raw.warning_active) {
    last_warning_sec_ = timestamp_sec;
    has_warning_ = true;
    result.warning_active = true;
  } else if (InHoldWindow(timestamp_sec, last_warning_sec_, has_warning_,
                          hold_sec)) {
    result.warning_active = true;
  } else {
    has_warning_ = false;
    result.warning_active = false;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
