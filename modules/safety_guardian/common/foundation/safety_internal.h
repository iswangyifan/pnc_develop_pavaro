/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_

#include <cstdint>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/guardian/guardian_state.h"
#include "stanley_controller_conf.pb.h"

namespace deepway {
namespace safety_guardian {

enum class LateralAvoidanceState {
  IDLE = 0,
  ACTIVE = 1,
};

enum class LateralAvoidanceMode {
  NONE = 0,
  SEARCH = 1,
  HOLD = 2,
};

inline const char* LateralAvoidanceStateName(LateralAvoidanceState state) {
  return state == LateralAvoidanceState::ACTIVE ? "ACTIVE" : "IDLE";
}

inline const char* LateralAvoidanceModeName(LateralAvoidanceMode mode) {
  if (mode == LateralAvoidanceMode::SEARCH) {
    return "SEARCH";
  }
  if (mode == LateralAvoidanceMode::HOLD) {
    return "HOLD";
  }
  return "";
}

class SafetyInternal {
 public:
  void Init();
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
  }
  void clear_followed_escape_path() {
    followed_escape_path_ = FollowedEscapePath{};
  }

  LateralAvoidanceState lateral_avoidance_state() const {
    return lateral_avoidance_state_;
  }
  void set_lateral_avoidance_state(LateralAvoidanceState state) {
    lateral_avoidance_state_ = state;
  }
  LateralAvoidanceMode lateral_avoidance_mode() const {
    return lateral_avoidance_mode_;
  }
  void set_lateral_avoidance_mode(LateralAvoidanceMode mode) {
    lateral_avoidance_mode_ = mode;
  }
  const std::string& lateral_avoidance_reason() const {
    return lateral_avoidance_reason_;
  }
  void set_lateral_avoidance_reason(std::string reason) {
    lateral_avoidance_reason_ = std::move(reason);
  }
  void reset_lateral_avoidance() {
    followed_escape_path_ = FollowedEscapePath{};
    lateral_avoidance_state_ = LateralAvoidanceState::IDLE;
    lateral_avoidance_mode_ = LateralAvoidanceMode::NONE;
    lateral_avoidance_reason_.clear();
    reset_planning_clear_exit_count();
    has_lateral_avoidance_update_sequence_ = false;
    lateral_avoidance_update_last_sequence_ = 0;
  }
  // Returns false if this sequence already ran the avoidance FSM.
  bool begin_lateral_avoidance_update(uint64_t sequence_num) {
    if (has_lateral_avoidance_update_sequence_ &&
        lateral_avoidance_update_last_sequence_ == sequence_num) {
      return false;
    }
    has_lateral_avoidance_update_sequence_ = true;
    lateral_avoidance_update_last_sequence_ = sequence_num;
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
  LateralAvoidanceState lateral_avoidance_state_ = LateralAvoidanceState::IDLE;
  LateralAvoidanceMode lateral_avoidance_mode_ = LateralAvoidanceMode::NONE;
  std::string lateral_avoidance_reason_;
  bool has_lateral_avoidance_update_sequence_ = false;
  uint64_t lateral_avoidance_update_last_sequence_ = 0;
  uint32_t planning_clear_exit_count_ = 0;
  bool has_planning_clear_exit_sequence_ = false;
  uint64_t planning_clear_exit_last_sequence_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
