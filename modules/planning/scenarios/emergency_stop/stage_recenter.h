/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_RECENTER_H_
#define PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_RECENTER_H_

#include "scenarios/stage.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class EmergencyStopStageRecenter : public Stage {
 public:
  EmergencyStopStageRecenter(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Stage::Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  Stage::Status FinishStage();
  Stage::Status GoToFinalStage();
  void UpdateStatus(const LaneChangeStatus::Status status_code,
                    const double timestamp,
                    const std::string& path_id);

  private:
    bool first_enter_stage_ = true;
    std::shared_ptr<ReferenceLineInfo> target_reference_line_info_;
    bool IsCurReferenceLineUsable(Frame* const frame);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_RECENTER_H_