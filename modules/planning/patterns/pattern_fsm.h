/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_PATTERN_FSM_H_
#define PLANNING_PATTERNS_PATTERN_FSM_H_

#include <memory>

#include "common/design_pattern/singleton.h"
#include "common/planning_internal/planning_internal.h"
#include "pattern.pb.h"
#include "platoon.pb.h"
#include "level_two_plus.pb.h"
#include "platoon_state.pb.h"
#include "lead_vehicle.pb.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/file/file.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

class PlatoonFsm {
 public:
  PlatoonFsm() = default;
  ~PlatoonFsm() = default;

  void Init(
      const std::shared_ptr<PlanningInternal>& internal,
      const PlatoonFsmConfig& config);

  bool Update(const pnc::PlatoonState& platoon_state);

  PlatoonMode platoon_mode() const;

 private:
  PlatoonMode platoon_mode_ = PlatoonMode::FOLLOW_MODE;

  std::shared_ptr<PlanningInternal> internal_;

  PlatoonFsmConfig config_;
};

class LevelTwoPlusFsm {
  public:
   LevelTwoPlusFsm() = default;
   ~LevelTwoPlusFsm() = default;

   void Init(const std::shared_ptr<PlanningInternal>& internal, 
   const LevelTwoPlusFsmConfig& config);

   bool Update();

   LevelTwoPlusMode level_two_plus_mode() const;
  
  private:
   LevelTwoPlusMode level_two_plus_mode_ = LevelTwoPlusMode::ICA;

   std::shared_ptr<PlanningInternal> internal_;

   LevelTwoPlusFsmConfig config_;
};


class PatternFsm {
 public:

  bool Init(const std::shared_ptr<PlanningInternal>& internal);

  bool Update(const pnc::PlatoonState& platoon_state,
              const pnc::LeadVehicles& lead_vehicles);

  PatternType pattern_type() const;

  PlatoonMode platoon_mode() const;

  LevelTwoPlusMode level_two_plus_mode() const;

  void CalculateDistanceToFirstLeader(const pnc::LeadVehicles& lead_vehicles);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  PatternFsmConfig config_;
  PatternType pattern_type_ = PatternType::AUTONOMY;
  PlatoonFsm platoon_fsm_;
  LevelTwoPlusFsm level_two_plus_fsm_;

 private:
  PatternFsm() {}
  DECLARE_SINGLETON(PatternFsm)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PATTERN_FSM_H_