/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/guardian/guardian_state.h"
#include "common/input/hnp_control_grace_gate.h"
#include "common/risk/risk_evidence.h"
#include "common/world/risk_triggered_frenet_fit.h"
#include "stanley_controller_conf.pb.h"

namespace deepway {
namespace safety_guardian {

enum class SearchFsmState {
  IDLE = 0,
  ACTIVE = 1,
};

// ACTIVE 子模式：BRAKE_ONLY=只纵向；SEARCH/HOLD=横向逃逸。
enum class SearchFsmMode {
  NONE = 0,
  SEARCH = 1,
  HOLD = 2,
  BRAKE_ONLY = 3,
};

inline const char* SearchFsmStateName(SearchFsmState state) {
  return state == SearchFsmState::ACTIVE ? "ACTIVE" : "IDLE";
}

inline const char* SearchFsmModeName(SearchFsmMode mode) {
  if (mode == SearchFsmMode::SEARCH) {
    return "SEARCH";
  }
  if (mode == SearchFsmMode::HOLD) {
    return "HOLD";
  }
  if (mode == SearchFsmMode::BRAKE_ONLY) {
    return "BRAKE_ONLY";
  }
  return "NONE";
}

class SafetyInternal {
 public:
  // Armed only by a released forward-obstacle brake; retained below the
  // risk tasks' minimum speed until startup is confirmed safe.
  struct ForwardStopHold {
    bool armed = false;
    bool holding = false;
    RiskEvidence evidence;
    double last_update_sec = 0.0;
  };
  ForwardStopHold forward_stop_hold;
  // Last brake actually published after output guards; base for release slew.
  struct PublishedBrake {
    bool valid = false;
    double decel_mps2 = 0.0;  // Positive magnitude.
    double time_sec = 0.0;
    // ACTIVE frames since the last positive brake demand; saturates.
    std::size_t frames_since_demand = std::numeric_limits<std::size_t>::max();
  };
  PublishedBrake published_brake;
  RiskTriggeredFrenetFit risk_triggered_frenet_fit;
  void Init();
  bool tight_curve_brake_only = false;
  // Shared HNP_CONTROL enter-grace for trajectory sanity A/B and sway Type A.
  HnpControlGraceGate hnp_control_grace_gate;
  // Hard steering stays suppressed until this time. A released steering
  // command sets it to now + 2s; negative means inactive.
  double safety_steering_suppress_until_sec = -1.0;
  bool HardSteeringSuppressed(double timestamp_sec) const {
    return safety_steering_suppress_until_sec >= 0.0 &&
           timestamp_sec < safety_steering_suppress_until_sec;
  }
  // Admission gate exemption lasts until the current avoidance episode ends.
  bool lateral_avoidance_started = false;
  // Entry-time IMMINENT+ road departure bypasses the tight-curve steering gate.
  bool road_departure_on_active_entry = false;
  // Latched while the current avoidance episode is driven by an ELKA path
  // (followed path source == EGO_ROAD_DEPARTURE). Survives frames where ELKA
  // falls back and publishes no path, so the handback budget does not flicker
  // between ELKA's and the shared lateral-avoidance value. Cleared on IDLE.
  bool elka_episode = false;
  double tight_curve_clear_since = -1.0;
  double tight_curve_last_time = -1.0;
  double tight_curve_min_radius_m = 0.0;
  bool tight_curve_has_sequence = false;
  uint64_t tight_curve_sequence = 0;
  void ClearCycleDebug();
  uint64_t NextSequence();
  uint64_t sequence_num() const { return sequence_num_; }

  GuardianState guardian_state() const { return guardian_state_; }
  void set_guardian_state(GuardianState state) { guardian_state_ = state; }

  const SafetyGuardianConfig& config() const { return config_; }
  void set_config(const SafetyGuardianConfig& config) { config_ = config; }

  const deepway::control::StanleyControllerConf& stanley_controller_conf()
      const {
    return stanley_controller_conf_;
  }
  void set_stanley_controller_conf(
      const deepway::control::StanleyControllerConf& conf) {
    stanley_controller_conf_ = conf;
    has_stanley_controller_conf_ = true;
  }
  bool has_stanley_controller_conf() const {
    return has_stanley_controller_conf_;
  }

  const FollowedEscapePath& followed_escape_path() const {
    return followed_escape_path_;
  }
  void set_followed_escape_path(const FollowedEscapePath& path) {
    followed_escape_path_ = path;
    if (path.valid && IsLateralEscapeType(path.type)) {
      lateral_avoidance_started = true;
    }
    if (path.valid && path.source == RiskType::EGO_ROAD_DEPARTURE) {
      elka_episode = true;
    }
  }
  void clear_followed_escape_path() {
    followed_escape_path_ = FollowedEscapePath{};
  }

  SearchFsmState search_fsm_state() const { return search_fsm_state_; }
  void set_search_fsm_state(SearchFsmState state) {
    search_fsm_state_ = state;
    if (state == SearchFsmState::IDLE) {
      lateral_avoidance_started = false;
      road_departure_on_active_entry = false;
      elka_episode = false;
      forward_stop_hold = ForwardStopHold{};
    }
  }
  SearchFsmMode search_fsm_mode() const { return search_fsm_mode_; }
  void set_search_fsm_mode(SearchFsmMode mode) { search_fsm_mode_ = mode; }
  const std::string& search_fsm_reason() const { return search_fsm_reason_; }
  void set_search_fsm_reason(std::string reason) {
    search_fsm_reason_ = std::move(reason);
  }
  void reset_search_fsm() {
    forward_stop_hold = ForwardStopHold{};
    published_brake = PublishedBrake{};
    lateral_avoidance_started = false;
    road_departure_on_active_entry = false;
    elka_episode = false;
    followed_escape_path_ = FollowedEscapePath{};
    search_fsm_state_ = SearchFsmState::IDLE;
    search_fsm_mode_ = SearchFsmMode::NONE;
    search_fsm_reason_.clear();
    reset_planning_clear_exit_count();
    has_search_fsm_update_sequence_ = false;
    search_fsm_update_last_sequence_ = 0;
  }

  // Returns false if this sequence already ran the search FSM.
  bool begin_search_fsm_update(uint64_t sequence_num) {
    if (has_search_fsm_update_sequence_ &&
        search_fsm_update_last_sequence_ == sequence_num) {
      return false;
    }
    has_search_fsm_update_sequence_ = true;
    search_fsm_update_last_sequence_ = sequence_num;
    return true;
  }

  uint32_t planning_clear_exit_count() const {
    return planning_clear_exit_count_;
  }
  void reset_planning_clear_exit_count() {
    planning_clear_exit_count_ = 0;
    has_planning_clear_exit_sequence_ = false;
    planning_clear_exit_last_sequence_ = 0;
  }
  // Count a planning-path-clear frame once per sequence.
  void note_planning_clear_exit_frame(uint64_t sequence_num) {
    if (has_planning_clear_exit_sequence_ &&
        planning_clear_exit_last_sequence_ == sequence_num) {
      return;
    }
    has_planning_clear_exit_sequence_ = true;
    planning_clear_exit_last_sequence_ = sequence_num;
    ++planning_clear_exit_count_;
  }

 private:
  uint64_t sequence_num_ = 0;
  GuardianState guardian_state_ = GuardianState::OBSERVE;
  SafetyGuardianConfig config_;
  deepway::control::StanleyControllerConf stanley_controller_conf_;
  bool has_stanley_controller_conf_ = false;
  FollowedEscapePath followed_escape_path_;
  SearchFsmState search_fsm_state_ = SearchFsmState::IDLE;
  SearchFsmMode search_fsm_mode_ = SearchFsmMode::NONE;
  std::string search_fsm_reason_;
  bool has_search_fsm_update_sequence_ = false;
  uint64_t search_fsm_update_last_sequence_ = 0;
  uint32_t planning_clear_exit_count_ = 0;
  bool has_planning_clear_exit_sequence_ = false;
  uint64_t planning_clear_exit_last_sequence_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
