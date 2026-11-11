/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_MIN_ALARM_HOLD_H_
#define SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_MIN_ALARM_HOLD_H_

#include "common/safety_codriver/alarm_output.h"

#include <cmath>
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

// Road-departure payload that is not a TTC but still decides the severity: a
// held frame must keep "the body is currently over the line" and the signed
// exceed, otherwise the curve gate would see a default/zero payload and cap a
// real current-body departure at WARNING.
template <typename T, typename = void>
struct HasCurrentBodyHitField : std::false_type {};
template <typename T>
struct HasCurrentBodyHitField<
    T, std::void_t<decltype(std::declval<T&>().current_body_hit)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasExceedField : std::false_type {};
template <typename T>
struct HasExceedField<T, std::void_t<decltype(std::declval<T&>().exceed_m)>>
    : std::true_type {};

// Road-departure severity cap decided by the check layer (the LEAD has already
// driven across this side's measured boundary, so the edge cannot be a real
// road edge ahead). A held frame replays the triggered payload -- including the
// predicted TTC that would otherwise re-promote it to CRITICAL -- so the cap
// flag has to survive the hold too. Without this the reason string kept
// reporting boundary_geometry_untrusted=1 while the ledger still escalated.
template <typename T, typename = void>
struct HasBoundaryGeometryUntrustedField : std::false_type {};
template <typename T>
struct HasBoundaryGeometryUntrustedField<
    T,
    std::void_t<decltype(std::declval<T&>().boundary_geometry_untrusted)>>
    : std::true_type {};

// Road-departure severity cap decided by the plan cross-check (the planning
// trajectory was the safer verdict). A held frame replays predicted_ttc_sec, so
// the cap has to survive the hold as well: otherwise the very frames that were
// deliberately held at IMMINENT come back as CRITICAL and ELKA switches to the
// escape target-l slew the cap exists to prevent.
template <typename T, typename = void>
struct HasCapSeverityAtImminentField : std::false_type {};
template <typename T>
struct HasCapSeverityAtImminentField<
    T, std::void_t<decltype(std::declval<T&>().cap_severity_at_imminent)>>
    : std::true_type {};

// Road-departure severity cap decided by the platoon-follow plan-hug rule. It
// is the third cap of the same kind, so it has to survive the hold as well:
// without it a frame that was held at WARNING because the follower was executing
// a plan that itself hugs the edge comes back as CRITICAL on the replayed TTC,
// and ELKA arms on exactly the case the cap exists to exclude.
template <typename T, typename = void>
struct HasPlatoonFollowPlanHugField : std::false_type {};
template <typename T>
struct HasPlatoonFollowPlanHugField<
    T,
    std::void_t<decltype(std::declval<T&>().platoon_follow_plan_hug)>>
    : std::true_type {};

// A predicted road-departure TTC at or above this value means "no prediction":
// the field default and the curve-gate cap are both 1e9. Matches the guard used
// when the severity is derived, so a held frame cannot be promoted from a value
// that would not have been promoted in the current frame.
constexpr double kMaxRestorablePredictedTtcSec = 100.0;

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
  // Drops a latched ego_hard_steering_warn so a safety steering command cannot
  // keep the light on through min_alarm_hold after the raw check is masked.
  void ResetHardSteering();
  void Apply(AlarmOutput* alarms, double timestamp_sec, double hold_sec);

 private:
  static constexpr int kChannelCount = 26;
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
        // Restore only a real prediction. min_alarm_hold_sec keeps the HMI
        // alarm channel on, but the ledger severity has to come from the
        // current frame: replaying an old TTC across the hold window used to
        // re-promote a departed frame to IMMINENT and arm ELKA again for up to
        // min_alarm_hold_sec after the true hit had already cleared (and after
        // the curve gate had capped the frame that produced it).
        if (std::isfinite(last_.predicted_ttc_sec) &&
            last_.predicted_ttc_sec <
                internal::kMaxRestorablePredictedTtcSec) {
          out.predicted_ttc_sec = last_.predicted_ttc_sec;
        }
      }
      if constexpr (internal::HasCurrentBodyHitField<Result>::value) {
        out.current_body_hit = last_.current_body_hit;
      }
      if constexpr (internal::HasExceedField<Result>::value) {
        out.exceed_m = last_.exceed_m;
      }
      if constexpr (internal::HasBoundaryGeometryUntrustedField<Result>::value) {
        out.boundary_geometry_untrusted = last_.boundary_geometry_untrusted;
      }
      if constexpr (internal::HasCapSeverityAtImminentField<Result>::value) {
        out.cap_severity_at_imminent = last_.cap_severity_at_imminent;
      }
      if constexpr (internal::HasPlatoonFollowPlanHugField<Result>::value) {
        out.platoon_follow_plan_hug = last_.platoon_follow_plan_hug;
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
