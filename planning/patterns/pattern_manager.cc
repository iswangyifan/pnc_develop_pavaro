/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "patterns/pattern_manager.h"

#include "patterns/autonomy/autonomy_pattern.h"
#include "patterns/platoon/platoon_pattern.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/platoon_fsm.h"

namespace deepway {
namespace planning {

bool PatternManager::Init(
    const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  RegisterPatterns();
  default_pattern_type_ = PatternType::AUTONOMY;
  current_pattern_ = CreatePattern(default_pattern_type_);
  return true;
}

void PatternManager::Update(const Frame& frame) {
  PatternType pattern_type = current_pattern_->pattern_type();

  ADEBUG << "Current pattern: " << PatternType_Name(pattern_type);

  (void)frame;

  if (current_pattern_->pattern_type() != PatternType::PLATOON &&
      PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
    pattern_type = PatternType::PLATOON;
  }
  if (current_pattern_->pattern_type() == PatternType::PLATOON &&
      PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
    pattern_type = PatternType::AUTONOMY;
  }

  if (current_pattern_->pattern_type() != pattern_type) {
    current_pattern_ = CreatePattern(pattern_type);
  }
}

void PatternManager::UpdatePlanningInternal(
    const PatternType& pattern_type) {
  (void)pattern_type;
}

bool PatternManager::RegisterPatterns() {
  if (!Pattern::LoadConfig(FLAGS_pattern_autonomy_config_file, 
                           &pattern_config_map_[PatternType::AUTONOMY])) {
    AERROR << "Register pattern AUTONOMY ERROR.";
    return false;
  }
  if (!Pattern::LoadConfig(FLAGS_pattern_platoon_config_file, 
                           &pattern_config_map_[PatternType::PLATOON])) {
    AERROR << "Register pattern PLATOON ERROR.";
    return false;
  }
  return true;
}

std::unique_ptr<Pattern> PatternManager::CreatePattern(
    const PatternType& pattern_type) {
    std::unique_ptr<Pattern> ptr;
  switch(pattern_type) {
    case PatternType::AUTONOMY:
      ptr.reset(new AutonomyPattern(pattern_config_map_[pattern_type], internal_));
      break;
    case PatternType::PLATOON:
      ptr.reset(new PlatoonPattern(pattern_config_map_[pattern_type], internal_));
      break;
    default:
      return nullptr;
  }

  if (ptr != nullptr) {
    ptr->Init(internal_);
  }

  return ptr;
}

} // namespace planning
} // namespace deepway