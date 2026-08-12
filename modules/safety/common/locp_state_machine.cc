#include "common/locp_state_machine.h"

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
    case LocpState::HOLD:
      return "HOLD";
    case LocpState::RECOVER:
      return "RECOVER";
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
      hold_recover_with_boundary_(true) {}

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
  active_time_limit_ = config_.active_max_base_sec();
  Reset();
}

void LocpStateMachine::Reset() {
  current_state_ = LocpState::OFF;
  state_timer_ = 0.0f;
  active_time_limit_ = config_.active_max_base_sec();
  hold_recover_with_boundary_ = true;
  t_stamp_object_lost_ = 0.0;
  lat_dist_latest_ = 10.0;
  function_confirm_count_ = 0;
  warning_confirm_count_ = 0;
  speed_hysteresis_candidate_ = false;
  function_enabled_ = false;
  warning_active_ = false;
  active_triggered_by_trajectory_collision_ = false;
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
        // Track the smallest edge clearance in ACTIVE to stabilize hold-exit.
        const double lat_clearance = ComputeLateralClearance(input);
        if (lat_clearance < lat_dist_latest_) {
          lat_dist_latest_ = lat_clearance;
        }
        if (input.triggered_by_trajectory_collision &&
            !active_triggered_by_trajectory_collision_) {
          active_triggered_by_trajectory_collision_ = true;
        }
        if (active_triggered_by_trajectory_collision_ &&
            state_timer_ < active_time_limit_) {
          AINFO << "locp keep ACTIVE for trajectory collision latch: "
                << "state_timer=" << state_timer_
                << " active_time_limit=" << active_time_limit_;
        } else if (ShouldExitToHold(input)) {
          TransitionTo(LocpState::HOLD);
        } else if (state_timer_ >= active_time_limit_) {
          TransitionTo(LocpState::HOLD);
        }
        break;
      }

      case LocpState::HOLD:
        t_stamp_object_lost_ = 0.0;  // reset obstacle lost timestamp when entering hold state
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
  // // track latest lat_dist for hold exit logic
  // lat_dist_latest_ = std::fabs(input.lat_dist);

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
  if (state == LocpState::ACTIVE) {
    active_triggered_by_trajectory_collision_ = false;
    lat_dist_latest_ = 10.0;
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

bool LocpStateMachine::ShouldExitToHold(const LocpInput& input) {
  // add lateral distance fade out to attention lateral distance to prevent
  // false exit to hold when the obstacle is temporally lost but actually still
  // close to ego vehicle.
  // use parabolic fade out
  // t = the time since the obstacle is lost;
  // (attention_lat_dis - immient_lat_dis)
  constexpr double max_fadeout_time = 2.0;  // seconds
  // const double attention_lat_dis = config_.attention_lat_dis();
  // const double immient_lat_dis = config_.immient_lat_dis();
  // detect input.lat_dist jump threshold
  constexpr double lat_distance_jump_threshold =
      3.0;  // meters, to detect if the lat_dist jump is due to obstacle lost or
            // due to actual obstacle movement. if jump is larger than this
            // threshold, consider it as obstacle lost and apply fade out logic.
            // otherwise consider it as actual obstacle movement and do not
            // apply fade out to prevent false hold exit.
  const double lat_clearance = ComputeLateralClearance(input);
  if ((lat_clearance - lat_dist_latest_) >
      lat_distance_jump_threshold) {
    //  enable fade out logic and store the timestamp when obstacle is lost
    t_stamp_object_lost_ = pnc::Time::NowInSeconds();
  }
  constexpr double fade_out_curve_parameter = 2.0;
  const double t_object_lost =
      pnc::Time::NowInSeconds() - t_stamp_object_lost_;
  if ((t_stamp_object_lost_ > 0.0) && (t_object_lost < max_fadeout_time)) {
    // alpha = np.clip(t_object_lost / max_fadeout_time, 0.0, 1.0)
    // fade_weight = np.power(alpha, fade_out_curve_parameter)
    // 
    // fade_out_lat_dis = clearance_latest + fade_weight *
    //                    (raw_clearance - clearance_latest)
    const double alpha = std::clamp(t_object_lost / max_fadeout_time, 0.0, 1.0);
    const double fade_weight = std::pow(alpha, fade_out_curve_parameter);
    const double fade_out_lat_dis =
      lat_dist_latest_ + fade_weight * (lat_clearance - lat_dist_latest_);
    // const double fade_out_lat_dis = lat_dist_latest_ + std::pow(t_object_lost / max_fadeout_time, 2) *
    //                                        (input.lat_dist - lat_dist_latest_) * fade_out_curve_parameter;
    ADEBUG << "locp hold exit check with fade out: lat_dist=" << input.lat_dist
           << " fade_out_lat_dis=" << fade_out_lat_dis
           << " t_object_lost=" << t_object_lost;
    const bool fade_out_exit = (fade_out_lat_dis > config_.lat_distance_exit_hold());
    ADEBUG << "locp hold exit check: fade_out_exit=" << fade_out_exit;
    if (fade_out_exit) {
      t_stamp_object_lost_ = 0.0;  // reset timestamp after fade out exit condition is met
    }
    return fade_out_exit;
  }
  return (input.risk <= RiskLevel::CAUTION) ||
         (lat_clearance > config_.lat_distance_exit_hold());
}

bool LocpStateMachine::ShouldExitToRecover() const { return true; }

bool LocpStateMachine::ShouldExitToMonitoring(const LocpInput& input) const {
  ADEBUG << "locp recover check: lat_ttc=" << input.lat_ttc
         << " lat_dist=" << input.lat_dist;

  return (state_timer_ >= config_.recover_max_sec());
}

}  // namespace safety
}  // namespace deepway
