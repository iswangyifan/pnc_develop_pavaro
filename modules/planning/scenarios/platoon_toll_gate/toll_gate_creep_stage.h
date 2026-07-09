/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_CREEP_STAGE_H_
#define PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_CREEP_STAGE_H_

#include <memory>
#include <limits>

#include "scenarios/stage.h"
#include "scenarios/common/lane_decider.h"
#include "scenarios/common/lane_break_decider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class TollGateCreepStage : public Stage {
 public:
  TollGateCreepStage(const pnc::StageConfig& config,
                  std::shared_ptr<PlanningInternal>& internal);
  
  Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  void UpdateStatus(const LaneChangeStatus::Status status_code,
                    const double timestamp,
                    const std::string& path_id);

  bool IsCurrentStageFinished(Frame* const frame);

  Stage::Status FinishStage();

  int BuildMandatoryStopAtBarrier(
      std::shared_ptr<ReferenceLineInfo> reference_line_info,
      Frame* frame);

 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
  std::unique_ptr<LaneBreakDecider> lane_break_decider_ptr_;

  bool has_made_mandatory_stop_ = false;
  int mandatory_stop_timeout_counter_ = 0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_CREEP_STAGE_H_