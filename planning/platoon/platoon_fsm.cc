/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/platoon_fsm.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

void PlatoonFsm::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const PlatoonFsmConfig& config) {
  internal_ = internal;
  config_ = config;
}

bool PlatoonFsm::Update(const pnc::PlatoonState& platoon_state) {
  PlatoonMode next_mode = platoon_mode_;
  switch (platoon_mode_) {
    case PlatoonMode::FOLLOW_MODE:
      if (platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE) {
        next_mode = PlatoonMode::TAIL_JOINING;
      } else if (platoon_state.state() ==
                 pnc::PlatoonState::FOLLOW_PLATOONING) {
        next_mode = PlatoonMode::FOLLOW_MODE;
      } else if (platoon_state.state() ==
                     pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE ||
                 platoon_state.state() ==
                     pnc::PlatoonState::FOLLOW_LEAVE_OPERATION) {
        next_mode = PlatoonMode::TAIL_DEPARTURE;
      }
      break;
    case PlatoonMode::TAIL_JOINING:
      if (platoon_state.state() == pnc::PlatoonState::FOLLOW_PLATOONING) {
        next_mode = PlatoonMode::FOLLOW_MODE;
      }
      break;
    case PlatoonMode::TAIL_DEPARTURE:
      if (platoon_state.state() == pnc::PlatoonState::FOLLOW_PLATOONING ||
          platoon_state.state() == pnc::PlatoonState::FOLLOW_LEAVE_FAILURE) {
        next_mode = PlatoonMode::FOLLOW_MODE;
      }
      break;
    default:
      break;
  }

  ADEBUG << "platoon_mode_: " << platoon_mode_ << ", next_mode: " << next_mode;
  platoon_mode_ = next_mode;

  return true;
}

PlatoonMode PlatoonFsm::platoon_mode() const {
  return platoon_mode_;
}

bool PatternFsm::Init(const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  bool status = pnc::File::GetProtoConfig<PatternFsmConfig>(
      FLAGS_pattern_fsm_config_file, &config_);
  if (!status) {
    AERROR << "Load pattern fsm config file error!";
    return false;
  }
  ADEBUG << "pattern fsm config: " << config_.ShortDebugString();
  platoon_fsm_.Init(internal, config_.platoon_fsm_config());
  return true;
}

bool PatternFsm::Update(const pnc::PlatoonState& platoon_state) {
  ADEBUG << "platoon_state: " << platoon_state.state();
  if (pattern_type_ == PatternType::AUTONOMY) {
    if ((platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE ||
         platoon_state.state() == pnc::PlatoonState::FOLLOW_PLATOONING) &&
        LeadVehicle::Instance()->is_valided()) {
      pattern_type_ = PatternType::PLATOON;
    }
  } else if (pattern_type_ == PatternType::PLATOON) {
    if (platoon_state.state() == pnc::PlatoonState::READY ||
        platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_OPERATION ||
        platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_FAILURE ||
        platoon_state.state() == pnc::PlatoonState::FAILURE ||
        !LeadVehicle::Instance()->is_valided()) {
      pattern_type_ = PatternType::AUTONOMY;
    }
  }
  ADEBUG << "pattern_type_: " << pattern_type_;

  if (pattern_type_ == PatternType::PLATOON) {
    platoon_fsm_.Update(platoon_state);
  }

  return true;
}

PatternType PatternFsm::pattern_type() const {
  return pattern_type_;
}

PlatoonMode PatternFsm::platoon_mode() const {
  return platoon_fsm_.platoon_mode();
}


} // namespace planning
} // namespace deepway