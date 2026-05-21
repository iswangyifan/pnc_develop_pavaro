/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_STOP_STAGE_H_
#define PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_STOP_STAGE_H_

#include <memory>

#include "scenarios/stage.h"
#include "scenarios/common/lane_decider.h"
#include "scenarios/common/lane_break_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class TollGateStopStage : public Stage {
 public:
  TollGateStopStage(const pnc::StageConfig& config,
                  std::shared_ptr<PlanningInternal>& internal);
  
  Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  void UpdateStatus(const LaneChangeStatus::Status status_code,
                    const double timestamp,
                    const std::string& path_id);

  bool IsCurrentStageFinished(Frame* const frame);

  int BuildStopDecisionConstantDecel(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      Frame* const frame);

  int BuildStopDecisionTollGateStop(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      Frame* const frame);

  Stage::Status FinishStage();

 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
  std::unique_ptr<LaneBreakDecider> lane_break_decider_ptr_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_STOP_STAGE_H_