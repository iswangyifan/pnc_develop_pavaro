#include "common/locp_state_machine.h"

#include <algorithm>

#include "common/logger.h"
#include "common/safety_gflags.h"

namespace {

const char* LocpStateName(deepway::safety::LocpState state) {
  switch (state) {
    case deepway::safety::LocpState::OFF:
      return "OFF";
    case deepway::safety::LocpState::MONITORING:
      return "MONITORING";
    case deepway::safety::LocpState::WARNING:
      return "WARNING";
    case deepway::safety::LocpState::ASSIST_READY:
      return "ASSIST_READY";
    case deepway::safety::LocpState::ACTIVE:
      return "ACTIVE";
    case deepway::safety::LocpState::HOLD:
      return "HOLD";
    case deepway::safety::LocpState::RECOVER:
      return "RECOVER";
    case deepway::safety::LocpState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}

}  // namespace

namespace deepway {
namespace safety {

LocpStateMachine::LocpStateMachine()
    : current_state_(LocpState::OFF),
      state_timer_(0.0f),
      active_time_limit_(100.0),
      hold_recover_with_boundary_(true) {}

void LocpStateMachine::Init(const SafetyConfig& config) {
  config_ = config;
  active_time_limit_ = config_.active_max_base_sec();
}

void LocpStateMachine::Reset() {
  current_state_ = LocpState::OFF;
  state_timer_ = 0.0f;
  active_time_limit_ = config_.active_max_base_sec();
  hold_recover_with_boundary_ = true;
}

void LocpStateMachine::Update(const LocpInput& input, LocpOutput& output) {
  //   LocpState prev_state = current_state_;
  state_timer_ += 1 / FLAGS_safety_loop_rate;

  // 1. state go off
  if (ShouldGoOff(input)) {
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
        if (input.v_kph >= config_.locp_min_vehicle_speed() &&
            input.v_kph <= config_.locp_max_vehicle_speed() &&
            input.system_health) {
          TransitionTo(LocpState::MONITORING);
        }
        break;

      case LocpState::MONITORING:
        if (ShouldEnterWarning(input)) {
          TransitionTo(LocpState::WARNING);
        } else if (ShouldEnterActive(input)) {
          TransitionTo(LocpState::ACTIVE);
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
        } else if (input.risk <= RiskLevel::ATTENTION) {
          TransitionTo(LocpState::WARNING);
        }
        break;

      case LocpState::ACTIVE:
        if (ShouldExitToHold(input)) {
          TransitionTo(LocpState::HOLD);
        } else if (state_timer_ >= active_time_limit_) {
          TransitionTo(LocpState::HOLD);
        }
        break;

      case LocpState::HOLD:
        if (state_timer_ >= config_.hold_duration_sec()) {
          if (hold_recover_with_boundary_ && input.lane_boundary_valid) {
            TransitionTo(LocpState::RECOVER);
          } else {
            TransitionTo(LocpState::MONITORING);
          }
        }
        break;

      case LocpState::RECOVER:
        if (ShouldExitToMonitoring(input)) {
          TransitionTo(LocpState::MONITORING);
        }
        break;

      case LocpState::FAILSAFE:
        if (input.system_health && state_timer_ > 0.5f) {
          TransitionTo(LocpState::MONITORING);
        }
        break;
    }
  }

  // update output
  output.state = current_state_;
  output.allow_steering = false;
  output.allow_braking = false;
  output.hmi_alert_type = 0;
  output.intervention_direction = 0.0f;

  switch (current_state_) {
    case LocpState::WARNING:
      output.hmi_alert_type = 1;
      break;
    case LocpState::ASSIST_READY:
      output.hmi_alert_type = 2;
      output.allow_steering = true;
      break;
    case LocpState::ACTIVE:
      output.allow_steering = true;
      output.allow_braking = (input.risk == RiskLevel::CRITICAL);
      output.hmi_alert_type = 3;
      // direction
      //NOTE intervention is flipped 
      output.intervention_direction = (input.lat_dist < 0 ? 1.0f : -1.0f); 
      break;
    case LocpState::HOLD:
      output.allow_steering = true;
      output.hmi_alert_type = 0;
      break;
    case LocpState::RECOVER:
      output.allow_steering = true;
      output.hmi_alert_type = 1;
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
    case LocpState::HOLD:
      hold_recover_with_boundary_ = true;
      break;
    default:
      break;
  }
}

void LocpStateMachine::OnStateExit(LocpState state) {
  // ==========
  (void)state;
}

bool LocpStateMachine::ShouldGoOff(const LocpInput& input) const {
  return (input.v_kph < config_.locp_min_vehicle_speed() ||
          input.v_kph > config_.locp_max_vehicle_speed()) ||
         !input.system_health;
}

bool LocpStateMachine::ShouldEnterWarning(const LocpInput& input) const {
  return input.risk >= RiskLevel::ATTENTION && !input.turn_signal;
}

bool LocpStateMachine::ShouldEnterAssistReady(const LocpInput& input) const {
  return input.risk >= RiskLevel::CAUTION && !input.turn_signal &&
         (input.lat_ttc < config_.lat_ttc_enter_assit_ready() || input.lat_dist < config_.lat_distance_enter_assit_ready());
}

bool LocpStateMachine::ShouldEnterActive(const LocpInput& input) const {
  return (input.risk >= RiskLevel::IMMINENT) && !input.turn_signal;
}

bool LocpStateMachine::ShouldExitToHold(const LocpInput& input) const {
  return (input.risk <= RiskLevel::CAUTION) || (input.lat_dist > config_.lat_distance_exit_hold());
}

bool LocpStateMachine::ShouldExitToRecover() const { return true; }

bool LocpStateMachine::ShouldExitToMonitoring(const LocpInput& input) const {
  ADEBUG << "locp recover check: lat_ttc=" << input.lat_ttc
         << " lat_dist=" << input.lat_dist;

  return (state_timer_ >= config_.recover_max_sec());
}

}  // namespace safety
}  // namespace deepway
