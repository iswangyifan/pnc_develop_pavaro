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
#include "scenarios/platoon_toll_gate/toll_gate_util.h"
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

  bool IsCurrentStageFinished(const toll_gate::TollGateContext& context);

  Stage::Status FinishStage();

 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
  std::unique_ptr<LaneBreakDecider> lane_break_decider_ptr_;

  // 本帧需要在收费站停止线处停车
  bool need_stop_at_stop_line_ = false;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_CREEP_STAGE_H_
