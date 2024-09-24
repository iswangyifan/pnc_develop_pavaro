/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/platoon_fsm.h"

namespace deepway {
namespace planning {

void PlatoonFsm::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const PlatoonFsmConfig& config) {
  internal_ = internal;
  config_ = config;
}

bool PlatoonFsm::Update() {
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

bool PatternFsm::Update(){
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