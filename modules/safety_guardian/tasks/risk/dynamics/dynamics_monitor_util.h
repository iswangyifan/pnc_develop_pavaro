/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_UTIL_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_UTIL_H_

#include <cmath>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"

namespace deepway {
namespace safety_guardian {

inline double DynamicsNominalPeriodSec(const DynamicsMonitorConfig& config) {
  return config.dynamics_nominal_period_sec > 0.0
             ? config.dynamics_nominal_period_sec
             : 0.1;
}

// Measures inter-frame dt with nominal fallback and max-gap clamp.
class DynamicsFrameClock {
 public:
  void Reset() {
    last_timestamp_sec_ = 0.0;
    has_last_timestamp_ = false;
  }

  double Advance(double timestamp_sec, double nominal_period_sec,
                 double max_delta_time_sec) {
    double dt = nominal_period_sec;
    if (has_last_timestamp_) {
      const double measured = timestamp_sec - last_timestamp_sec_;
      if (std::isfinite(measured) && measured > 0.0 &&
          measured <= max_delta_time_sec) {
        dt = measured;
      }
    }
    last_timestamp_sec_ = timestamp_sec;
    has_last_timestamp_ = true;
    return dt;
  }

  double Advance(double timestamp_sec, const DynamicsMonitorConfig& config) {
    return Advance(timestamp_sec, DynamicsNominalPeriodSec(config),
                   config.dynamics_max_delta_time_sec);
  }

 private:
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
};

inline void FillTriggeredResult(DynamicsMonitorCheckResult* result,
                                const char* code, const char* metric_name,
                                double metric, const char* metric_unit,
                                double duration_sec) {
  if (result == nullptr) {
    return;
  }
  result->triggered = true;
  result->code = code;
  result->metric_name = metric_name;
  result->metric = metric;
  result->metric_unit = metric_unit;
  result->duration_sec = duration_sec;
  result->reason = result->info;
}

inline const char* Yn(bool value) { return value ? "Y" : "N"; }

inline bool IsPositiveFinite(double value) {
  return std::isfinite(value) && value > 0.0;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_UTIL_H_
