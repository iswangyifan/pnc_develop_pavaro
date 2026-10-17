/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"

#include <cmath>

#include "scenarios/emergency_pull_over/stage_lane_change.h"
#include "scenarios/emergency_pull_over/stage_slow_down.h"
#include "scenarios/emergency_pull_over/stage_approach.h"
#include "scenarios/emergency_pull_over/stage_standby.h"

#include "common/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

constexpr double kMaxEgoLateralOffset = 3.5;
constexpr double kOutOfRoadTolerance = 0.3;

std::unique_ptr<Stage> EmergencyPullOverScenario::CreateStage(
    const pnc::StageConfig& stage_config, 
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Stage> stage_ptr = nullptr;
  pnc::StageType stage_type = stage_config.stage_type();
  ADEBUG << "EmergencyPullOverScenario::CreateStage, stage_type: " << stage_type;
  switch (stage_type) {
    case pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new EmergencyPullOverStageLaneChange(stage_config, internal));
      break;
    }
    case pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN: {
      stage_ptr = std::unique_ptr<Stage>(
          new EmergencyPullOverStageSlowDown(stage_config, internal));
      break;
    }
    case pnc::StageType::EMERGENCY_PULL_OVER_APPROACH: {
      stage_ptr = std::unique_ptr<Stage>(
          new EmergencyPullOverStageApproach(stage_config, internal));
      break;
    }
    case pnc::StageType::EMERGENCY_PULL_OVER_STANDBY: {
      stage_ptr = std::unique_ptr<Stage>(
          new EmergencyPullOverStageStandby(stage_config, internal));
      break;
    }
    default: {
      stage_ptr = nullptr;
      break;
    }
  }
  if (stage_ptr) {
    stage_ptr->SetScenarioConfig(&config_);
  }
  return stage_ptr;
}

std::shared_ptr<ReferenceLineInfo>
EmergencyPullOverScenario::SelectReferenceLineInfo(Frame* const frame) {
  auto cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
  if (cur_reference_line_info &&
      !IsEgoOffReferenceLine(*cur_reference_line_info, *frame)) {
    return cur_reference_line_info;
  }
  if (LeadVehicle::Instance()->is_valided() &&
      frame->GetPlatoonLeaderReferenceLineInfo()) {
    return frame->GetPlatoonLeaderReferenceLineInfo();
  }
  if (FLAGS_enable_vehicle_follow_scenario &&
      TargetVehicle::Instance()->has_target_vehicle() &&
      frame->GetSocialTargetVehicleReferenceLineInfo()) {
    return frame->GetSocialTargetVehicleReferenceLineInfo();
  }
  // 没有可替代的线，仍用当前车道
  return cur_reference_line_info;
}

bool EmergencyPullOverScenario::IsEgoOffReferenceLine(
    const ReferenceLineInfo& reference_line_info, const Frame& frame) {
  const auto& reference_line = reference_line_info.reference_line();
  const auto& start_point = frame.planning_start_point().path_point();
  pnc::SLPoint ego_sl;
  if (!reference_line.XYToSL(pnc::Vec2d(start_point.x(), start_point.y()),
                             &ego_sl)) {
    return false;
  }
  if (std::fabs(ego_sl.l()) > kMaxEgoLateralOffset) {
    ADEBUG << "Ego off ref line " << reference_line.id()
           << ", l: " << ego_sl.l();
    return true;
  }
  // 牵引车框超出道路边界（转弯时车头先出去，只看中心会晚）
  const auto& tractor_sl = reference_line_info.tractor_sl_boundary();
  double road_left_width = 0.0;
  double road_right_width = 0.0;
  if (reference_line.GetRoadWidth(ego_sl.s(), &road_left_width,
                                  &road_right_width) &&
      (tractor_sl.end_l() > road_left_width + kOutOfRoadTolerance ||
       tractor_sl.start_l() < -road_right_width - kOutOfRoadTolerance)) {
    ADEBUG << "Ego out of road on ref line " << reference_line.id()
           << ", tractor l: [" << tractor_sl.start_l() << ", "
           << tractor_sl.end_l() << "], road: [" << -road_right_width << ", "
           << road_left_width << "]";
    return true;
  }
  return false;
}

} // namespace planning
} // namespace deepway