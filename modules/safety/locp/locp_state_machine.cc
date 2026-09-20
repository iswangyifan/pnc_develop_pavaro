#include "locp/locp_state_machine.h"

#include <algorithm>
#include <cmath>
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"

namespace {

double ComputeLateralClearance(const deepway::safety::LocpInput& input) {
  return std::max(0.0, std::fabs(input.lat_dist) - input.ego_half_width_m);
}

}  // namespace

namespace deepway {
namespace safety {

const char* LocpStateName(LocpState state) {
  switch (state) {
    case LocpState::OFF:
      return "OFF";
    case LocpState::MONITORING:
      return "MONITORING";
    case LocpState::WARNING:
      return "WARNING";
    case LocpState::ASSIST_READY:
      return "ASSIST_READY";
    case LocpState::ACTIVE:
      return "ACTIVE";
    case LocpState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}

const char* RiskLevelName(RiskLevel risk) {
  switch (risk) {
    case RiskLevel::NONE:
      return "NONE";
    case RiskLevel::CAUTION:
      return "CAUTION";
    case RiskLevel::ATTENTION:
      return "ATTENTION";
    case RiskLevel::IMMINENT:
      return "IMMINENT";
    case RiskLevel::CRITICAL:
      return "CRITICAL";
  }
  return "UNKNOWN";
}

LocpStateMachine::LocpStateMachine()
    : current_state_(LocpState::OFF),
      state_timer_(0.0f),
      active_time_limit_(100.0),
      exit_active_confirm_count_(0) {}

void LocpStateMachine::Init(const SafetyConfig& config) {
  config_ = config;
  const double speed_range =
      config_.locp_max_vehicle_speed() - config_.locp_min_vehicle_speed();
  const double max_hysteresis = std::max(0.0, speed_range * 0.5);
  speed_hysteresis_kph_ =
      std::max(0.0, std::min(config_.locp_speed_hysteresis_kph(),
                             max_hysteresis));
  enable_confirm_cycles_ =
      std::max<uint32_t>(1, config_.locp_enable_confirm_cycles());
  disable_confirm_cycles_ =
      std::max<uint32_t>(1, config_.locp_disable_confirm_cycles());
  warning_on_confirm_cycles_ =
      std::max<uint32_t>(1, config_.locp_warning_on_confirm_cycles());
  warning_off_confirm_cycles_ =
      std::max<uint32_t>(1, config_.locp_warning_off_confirm_cycles());
  exit_active_confirm_cycles_ =
      config.has_locp_exit_active_confirm_cycles()
          ? std::max<uint32_t>(1, config.locp_exit_active_confirm_cycles())
          : 0;   
  active_time_limit_ = config_.active_max_base_sec();
  Reset();
}

void LocpStateMachine::Reset() {
  current_state_ = LocpState::OFF;
  state_timer_ = 0.0f;
  active_time_limit_ = config_.active_max_base_sec();
  function_confirm_count_ = 0;
  warning_confirm_count_ = 0;
  speed_hysteresis_candidate_ = false;
  function_enabled_ = false;
  warning_active_ = false;
  active_triggered_by_trajectory_collision_ = false;
  exit_active_confirm_count_ = 0;
}

void LocpStateMachine::Update(const LocpInput& input, LocpOutput& output) {
  //   LocpState prev_state = current_state_;
  state_timer_ += 1 / FLAGS_safety_loop_rate;
  if (input.system_health) {
    UpdateFunctionAvailability(input);
  } else {
    speed_hysteresis_candidate_ = false;
    function_enabled_ = false;
    function_confirm_count_ = 0;
  }
  // 1. state go off
  if (ShouldGoOff()) {
    TransitionTo(LocpState::OFF);
  }
  // 2. fail safe
  else if (!input.system_health) {
    TransitionTo(LocpState::FAILSAFE);
  }
  // 3. normal state transition
  else {
    switch (current_state_) {
      case LocpState::OFF:
        if (function_enabled_ && input.system_health) {
          TransitionTo(LocpState::MONITORING);
        }
        break;

      case LocpState::MONITORING:
        if (ShouldEnterWarning(input)) {
          TransitionTo(LocpState::WARNING);
        } else if (ShouldEnterActive(input)) {
          TransitionTo(LocpState::ACTIVE);
          if (input.triggered_by_trajectory_collision) {
            active_triggered_by_trajectory_collision_ = true;
          }
        }
        
        break;

      case LocpState::WARNING:
        if (ShouldEnterAssistReady(input)) {
          TransitionTo(LocpState::ASSIST_READY);
        } else if (input.risk == RiskLevel::NONE) {
          TransitionTo(LocpState::MONITORING);
        }
        break;

      case LocpState::ASSIST_READY:
        if (ShouldEnterActive(input)) {
          TransitionTo(LocpState::ACTIVE);
          if (input.triggered_by_trajectory_collision) {
            active_triggered_by_trajectory_collision_ = true;
          }
        } else if (input.risk <= RiskLevel::ATTENTION) {
          TransitionTo(LocpState::WARNING);
        }
        break;

      case LocpState::ACTIVE: {
        if (input.triggered_by_trajectory_collision &&
            !active_triggered_by_trajectory_collision_) {
          active_triggered_by_trajectory_collision_ = true;
        }
        // The timer runs unconditionally from ACTIVE entry so the
        // system never stays in ACTIVE beyond active_time_limit_.
        // After 8s (by default) it exits and hands back to the main
        // function regardless of risk level.
        if (active_triggered_by_trajectory_collision_ &&
            state_timer_ < active_time_limit_ &&
            !input.recovery_completed) {
          AINFO << "locp keep ACTIVE for trajectory collision latch: "
                << "state_timer=" << state_timer_
                << " active_time_limit=" << active_time_limit_;
          exit_active_confirm_count_ = 0;  // reset debounce while latched
        } else if (state_timer_ >= active_time_limit_) {
          TransitionTo(LocpState::MONITORING);
        } else if (ShouldExitActive(input)) {
          TransitionTo(LocpState::MONITORING);
        }
        // Do NOT reset counter here — ShouldExitActive manages it internally.
        break;
      }

      case LocpState::FAILSAFE:
        if (input.system_health && state_timer_ > 0.5f) {
          TransitionTo(LocpState::MONITORING);
        }
        break;
    }
  }

  UpdateWarningFilter(input);

  // update output
  output.state = current_state_;
  output.allow_steering = false;
  output.allow_braking = false;
  output.warning_active = warning_active_;
  output.hmi_alert_type = warning_active_ ? 1 : 0;
  output.intervention_direction = 0.0f;

  switch (current_state_) {
    case LocpState::WARNING:
      break;
    case LocpState::ASSIST_READY:
      output.hmi_alert_type = 2;
      output.allow_steering = true;
      break;
    case LocpState::ACTIVE:
      output.allow_steering = true;
      output.allow_braking = (input.risk == RiskLevel::CRITICAL);
      output.hmi_alert_type = 3;
      //NOTE intervention is flipped 
      output.intervention_direction = (input.lat_dist < 0 ? 1.0f : -1.0f); 
      break;
    case LocpState::FAILSAFE:
      output.hmi_alert_type = 4;
      break;
    default:
      break;
  }
}

void LocpStateMachine::TransitionTo(LocpState new_state) {
  if (current_state_ == new_state) return;

  AINFO << "locp state machine: " << LocpStateName(current_state_)
        << " -> " << LocpStateName(new_state);
  OnStateExit(current_state_);

  current_state_ = new_state;
  state_timer_ = 0.0f;
  OnStateEnter(new_state);
}

void LocpStateMachine::OnStateEnter(LocpState state) {
  switch (state) {
    case LocpState::ACTIVE:
      active_time_limit_ = config_.active_max_base_sec();
      break;
    default:
      break;
  }
}

void LocpStateMachine::OnStateExit(LocpState state) {
  if (state == LocpState::ACTIVE) {
    active_triggered_by_trajectory_collision_ = false;
  }
}

void LocpStateMachine::UpdateFunctionAvailability(const LocpInput& input) {
  const double enable_min =
      config_.locp_min_vehicle_speed() + speed_hysteresis_kph_;
  const double enable_max =
      config_.locp_max_vehicle_speed() - speed_hysteresis_kph_;
  const double disable_min =
      config_.locp_min_vehicle_speed() - speed_hysteresis_kph_;
  const double disable_max =
      config_.locp_max_vehicle_speed() + speed_hysteresis_kph_;

  bool candidate = speed_hysteresis_candidate_;
  if (candidate) {
    if (input.v_kph < disable_min || input.v_kph > disable_max) {
      candidate = false;
    }
  } else if (input.v_kph >= enable_min && input.v_kph <= enable_max) {
    candidate = true;
  }
  speed_hysteresis_candidate_ = candidate;

  if (candidate == function_enabled_) {
    function_confirm_count_ = 0;
    return;
  }

  ++function_confirm_count_;
  const uint32_t required_cycles =
      candidate ? enable_confirm_cycles_ : disable_confirm_cycles_;
  if (function_confirm_count_ >= required_cycles) {
    function_enabled_ = candidate;
    function_confirm_count_ = 0;
    AINFO << "locp function availability changed: enabled="
          << function_enabled_ << " speed_kph=" << input.v_kph;
  }
}

void LocpStateMachine::UpdateWarningFilter(const LocpInput& input) {
  const bool warning_candidate =
      function_enabled_ && input.risk == RiskLevel::ATTENTION &&
      !input.turn_signal;
  if (warning_candidate == warning_active_) {
    warning_confirm_count_ = 0;
    return;
  }

  ++warning_confirm_count_;
  const uint32_t required_cycles = warning_candidate
                                       ? warning_on_confirm_cycles_
                                       : warning_off_confirm_cycles_;
  if (warning_confirm_count_ >= required_cycles) {
    warning_active_ = warning_candidate;
    warning_confirm_count_ = 0;
    AINFO << "locp warning filter changed: active=" << warning_active_
          << " risk=" << static_cast<int>(input.risk);
  }
}

bool LocpStateMachine::ShouldGoOff() const {
  return !function_enabled_;
}

bool LocpStateMachine::ShouldEnterWarning(const LocpInput& input) const {
  return input.risk >= RiskLevel::ATTENTION && !input.turn_signal;
}

bool LocpStateMachine::ShouldEnterAssistReady(const LocpInput& input) const {
  const double lat_clearance = ComputeLateralClearance(input);
  return input.risk >= RiskLevel::CAUTION && !input.turn_signal &&
         (input.lat_ttc < config_.lat_ttc_enter_assit_ready() ||
          lat_clearance < config_.lat_distance_enter_assit_ready());
}

bool LocpStateMachine::ShouldEnterActive(const LocpInput& input) const {
  return (input.risk >= RiskLevel::IMMINENT) && !input.turn_signal
      && !input.locp_active_suppressed;
}

bool LocpStateMachine::ShouldExitActive(const LocpInput& input) {
  const bool risk_low = (input.risk <= RiskLevel::CAUTION);
  if (!risk_low) {
    exit_active_confirm_count_ = 0;
    return false;
  }
  // Require Frenet recovery completion before exiting ACTIVE to prevent
  // sudden steering release while the vehicle is still steering back to
  // the reference path. The active_time_limit_ timeout in the ACTIVE
  // state handler provides a safety override for this check.
  if (!input.recovery_completed) {
    exit_active_confirm_count_ = 0;
    return false;
  }
  ++exit_active_confirm_count_;
  const bool confirmed = (exit_active_confirm_count_ >= exit_active_confirm_cycles_);
  if (confirmed) {
    AINFO << "locp exit active confirmed after " << exit_active_confirm_count_
          << " consecutive frames with risk=" << RiskLevelName(input.risk);
    exit_active_confirm_count_ = 0;
  }
  return confirmed;
}

}  // namespace safety
}  // namespace deepway
