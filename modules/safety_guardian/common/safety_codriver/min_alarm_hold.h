/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_MIN_ALARM_HOLD_H_
#define SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_MIN_ALARM_HOLD_H_

#include "common/safety_codriver/alarm_output.h"

#include <type_traits>
#include <utility>

namespace deepway {
namespace safety_guardian {

namespace internal {

// Detection helpers: some check results carry extra triggered-payload fields
// (e.g. PlanningMonitorCheckResult::side / predicted_ttc_sec) that must be
// preserved across the hold window, while others (DynamicsMonitorCheckResult)
// do not have them. Detect the members instead of hard-coding the type so this
// header stays free of task-layer includes.
template <typename T, typename = void>
struct HasSideField : std::false_type {};
template <typename T>
struct HasSideField<T, std::void_t<decltype(std::declval<T&>().side)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasPredictedTtcField : std::false_type {};
template <typename T>
struct HasPredictedTtcField<
    T, std::void_t<decltype(std::declval<T&>().predicted_ttc_sec)>>
    : std::true_type {};

}  // namespace internal

// Keeps a boolean alarm active for hold_sec after the last raw true.
class MinAlarmHold {
 public:
  void Reset() {
    last_active_sec_ = 0.0;
    has_last_ = false;
  }

  bool Apply(bool raw_active, double timestamp_sec, double hold_sec);

 private:
  double last_active_sec_ = 0.0;
  bool has_last_ = false;
};

// Holds every AlarmOutput channel with the same min duration.
class AlarmOutputHold {
 public:
  void Reset();
  void Apply(AlarmOutput* alarms, double timestamp_sec, double hold_sec);

 private:
  static constexpr int kChannelCount = 30;
  MinAlarmHold channels_[kChannelCount];
};

// Keeps a check result's triggered payload for hold_sec after the last raw hit.
// Extra fields on Result (info, ...) stay from the current frame.
template <typename Result>
class TriggeredIssueHold {
 public:
  void Reset() {
    hold_.Reset();
    last_ = Result{};
  }

  Result Apply(const Result& raw, double timestamp_sec, double hold_sec) {
    Result out = raw;
    const bool active = hold_.Apply(raw.triggered, timestamp_sec, hold_sec);
    if (raw.triggered) {
      last_ = raw;
    } else if (active) {
      out.code = last_.code;
      out.target_id = last_.target_id;
      out.reason = last_.reason;
      out.metric_name = last_.metric_name;
      out.metric = last_.metric;
      out.metric_unit = last_.metric_unit;
      out.duration_sec = last_.duration_sec;
      // Preserve optional triggered-payload fields when the Result type has
      // them (road-departure severity depends on predicted_ttc_sec; side is
      // surfaced to the ledger). No-op for types without these members.
      if constexpr (internal::HasSideField<Result>::value) {
        out.side = last_.side;
      }
      if constexpr (internal::HasPredictedTtcField<Result>::value) {
        out.predicted_ttc_sec = last_.predicted_ttc_sec;
      }
    }
    out.triggered = active;
    return out;
  }

 private:
  MinAlarmHold hold_;
  Result last_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_MIN_ALARM_HOLD_H_
