/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pattern_fsm.h"
#include "platoon/lead_vehicle.h"
#include "common/truck_state/truck_state_provider.h"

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


void LevelTwoPlusFsm::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const LevelTwoPlusFsmConfig& config) {
  internal_ = internal;
  config_ = config;
}

bool LevelTwoPlusFsm::Update() {
  LevelTwoPlusMode next_mode = level_two_plus_mode_;
  switch(level_two_plus_mode_) {
    case LevelTwoPlusMode::ACC:

      break;
    case LevelTwoPlusMode::ICA: 

      break;
    case LevelTwoPlusMode::IPA:

      break;
    default:
      break;
  }

  ADEBUG << "level_two_plus_mode_: " << level_two_plus_mode_
         << ", next_mode: " << next_mode;
  level_two_plus_mode_ = next_mode;

  return true;
}

LevelTwoPlusMode LevelTwoPlusFsm::level_two_plus_mode() const {
  return level_two_plus_mode_;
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
  level_two_plus_fsm_.Init(internal, config_.level_two_plus_fms_config());

  return true;
}

bool PatternFsm::Update(const pnc::PlatoonState& platoon_state,
                        const pnc::LeadVehicles& lead_vehicles) {
  ADEBUG << "platoon_state: " << platoon_state.state();
  //TODO(wsy)：switch pattern by AVCU command
  if (pattern_type_ == PatternType::AUTONOMY) {
    if ((platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE ||
         platoon_state.state() == pnc::PlatoonState::FOLLOW_PLATOONING) &&
        LeadVehicle::Instance()->is_valided()) {
      pattern_type_ = PatternType::PLATOON;
    }
  } else if (pattern_type_ == PatternType::PLATOON) {
    if ((platoon_state.state() == pnc::PlatoonState::READY ||
         platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_OPERATION ||
         platoon_state.state() == pnc::PlatoonState::FOLLOW_JOIN_FAILURE ||
         platoon_state.state() == pnc::PlatoonState::FAILURE ||
         !LeadVehicle::Instance()->is_valided()) &&
        platoon_state.state() != pnc::PlatoonState::FOLLOW_LEAVE_OPERATION) {
      pattern_type_ = PatternType::AUTONOMY;
    }
  } else if (pattern_type_ == PatternType::L2_PLUS) {


  }
  ADEBUG << "pattern_type_: " << pattern_type_;

  if (pattern_type_ == PatternType::PLATOON) {
    platoon_fsm_.Update(platoon_state);
  } else if (pattern_type_ == PatternType::L2_PLUS) {
    level_two_plus_fsm_.Update();
  }

  CalculateDistanceToFirstLeader(lead_vehicles);

  return true;
}

PatternType PatternFsm::pattern_type() const {
  return pattern_type_;
}

PlatoonMode PatternFsm::platoon_mode() const {
  return platoon_fsm_.platoon_mode();
}

LevelTwoPlusMode PatternFsm::level_two_plus_mode() const {
  return level_two_plus_fsm_.level_two_plus_mode();
}

void PatternFsm::CalculateDistanceToFirstLeader(
    const pnc::LeadVehicles& lead_vehicles) {
  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  double ego_x = truck_state.tractor_state().x();
  double ego_y = truck_state.tractor_state().y();
  double distance = pnc::kMathBigEpsilon;

  int leader_id = 99990;
  double leader_x = ego_x;
  double leader_y = ego_y;
  for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
    if (lead_vehicle.id() == leader_id) {
      leader_x = lead_vehicle.global_localize_state().x();
      leader_y = lead_vehicle.global_localize_state().y();
    }
  }
  distance = std::hypot(ego_x - leader_x, ego_y - leader_y);
  ADEBUG << "distance_to_leader: " << distance;
  internal_->mutable_planning_status()
      ->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_distance_to_leader(distance);
}

} // namespace planning
} // namespace deepway