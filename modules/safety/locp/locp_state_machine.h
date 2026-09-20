/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_COMMON_LOCP_STATE_MACHINE_H_
#define SAFETY_COMMON_LOCP_STATE_MACHINE_H_

#include <cstdint>

#include "safety_config.pb.h"

namespace deepway {
namespace safety {

enum class RiskLevel { NONE, ATTENTION, CAUTION, IMMINENT, CRITICAL };

enum class LocpState {
  OFF = 0,
  MONITORING = 1,
  WARNING = 2,
  ASSIST_READY = 3,
  ACTIVE = 4,
  FAILSAFE = 7
};

// Returns human-readable name for a LocpState, used for logging.
const char* LocpStateName(LocpState state);

// Returns human-readable name for a RiskLevel, used for logging.
const char* RiskLevelName(RiskLevel risk);

struct LocpInput {
  bool turn_signal;
  bool lane_boundary_valid;
  bool system_health;
  RiskLevel risk;
  double v_kph;
  double brake_pedal;
  double lat_ttc;
  // Signed obstacle lateral position in vehicle frame (centerline-based).
  double lat_dist;
  // Ego half width used to convert lat_dist to edge clearance.
  double ego_half_width_m{0.0};
  double right_lat_ttc;
  double right_lat_dist;
  bool triggered_by_trajectory_collision{false};
  bool locp_active_suppressed{false};  // set by CheckLocpEnable when evasion space/grid blocks ACTIVE
  bool recovery_completed{false};  // Frenet recovery phase done (l → 0)
};

struct LocpOutput {
  bool allow_steering;
  bool allow_braking;
  bool warning_active;
  int hmi_alert_type;  // 0:无报警 1:预警 2:预触发 3:主动介入 4:故障
  LocpState state;
  double intervention_direction;  //NOTE fixed  1 = left, -1 = right
};

class LocpStateMachine {
 public:
  LocpStateMachine();

  void Update(const LocpInput& input, LocpOutput& output);

  void Reset();

  void Init(const SafetyConfig& config);

  LocpState GetCurrentState() const { return current_state_; }

  // Reset the ACTIVE state timer to 0.  Used when risk reappears during
  // Frenet recovery so the vehicle gets a full avoidance window again.
  void ResetActiveTimer() { state_timer_ = 0.0; }

  // Hard-exit ACTIVE to MONITORING (used when the Frenet trajectory keeps
  // failing and no safe steering command can be produced).  This genuinely
  // transitions the internal state (via TransitionTo), which also clears
  // active_triggered_by_trajectory_collision_ and resets state_timer_, so
  // the collision latch cannot re-assert ACTIVE next frame.
  void ForceExitActive() { TransitionTo(LocpState::MONITORING); }

 private:
  void TransitionTo(LocpState new_state);
  void UpdateFunctionAvailability(const LocpInput& input);
  void UpdateWarningFilter(const LocpInput& input);
  bool ShouldGoOff() const;
  bool ShouldEnterWarning(const LocpInput& input) const;
  bool ShouldEnterAssistReady(const LocpInput& input) const;
  bool ShouldEnterActive(const LocpInput& input) const;
  bool ShouldExitActive(const LocpInput& input);

  void OnStateEnter(LocpState state);
  void OnStateExit(LocpState state);

  LocpState current_state_;
  double state_timer_;
  double active_time_limit_;
  double speed_hysteresis_kph_{1.0};
  uint32_t enable_confirm_cycles_{3};
  uint32_t disable_confirm_cycles_{3};
  uint32_t warning_on_confirm_cycles_{2};
  uint32_t warning_off_confirm_cycles_{5};
  uint32_t function_confirm_count_{0};
  uint32_t warning_confirm_count_{0};
  bool speed_hysteresis_candidate_{false};
  bool function_enabled_{false};
  bool warning_active_{false};
  bool active_triggered_by_trajectory_collision_{false};
  uint32_t exit_active_confirm_cycles_{3};     // consecutive frames below threshold to exit ACTIVE
  uint32_t exit_active_confirm_count_{0};       // current consecutive count
  SafetyConfig config_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCP_STATE_MACHINE_H_
