/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_COMMON_LOCP_STATE_MACHINE_H_
#define SAFETY_COMMON_LOCP_STATE_MACHINE_H_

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
  HOLD = 5,
  RECOVER = 6,
  FAILSAFE = 7
};

struct LocpInput {
  RiskLevel risk;
  double v_kph;
  bool turn_signal;
  double brake_pedal;
  bool lane_boundary_valid;
  bool system_health;
  double lat_ttc;
  double lat_dist;
  double right_lat_ttc;
  double right_lat_dist;
};

struct LocpOutput {
  LocpState state;
  bool allow_steering;
  bool allow_braking;
  int hmi_alert_type;  // 0:无报警 1:预警 2:预触发 3:主动介入 4:故障
  double intervention_direction;  //NOTE fixed  1 = left, -1 = right
};

class LocpStateMachine {
 public:
  LocpStateMachine();

  void Update(const LocpInput& input, LocpOutput& output);

  void Reset();

  void Init(const SafetyConfig& config);

  LocpState GetCurrentState() const { return current_state_; }

 private:
  void TransitionTo(LocpState new_state);
  bool ShouldGoOff(const LocpInput& input) const;
  bool ShouldEnterWarning(const LocpInput& input) const;
  bool ShouldEnterAssistReady(const LocpInput& input) const;
  bool ShouldEnterActive(const LocpInput& input) const;
  bool ShouldExitToHold(const LocpInput& input) const;
  bool ShouldExitToRecover() const;
  bool ShouldExitToMonitoring(const LocpInput& input) const;

  void OnStateEnter(LocpState state);
  void OnStateExit(LocpState state);

  LocpState current_state_;
  double state_timer_;
  double active_time_limit_;
  bool hold_recover_with_boundary_;  // HOLD 后是否允许 RECOVER（有边界时为
                                     // true）
  SafetyConfig config_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCP_STATE_MACHINE_H_
