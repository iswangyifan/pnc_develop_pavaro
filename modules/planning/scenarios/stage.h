/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_STAGE_H_
#define PLANNING_SCENARIOS_STAGE_H_

#include <vector>
#include <map>
#include <memory>
#include <string>

#include "tasks/task.h"
#include "common/frame/frame.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/planning_internal/planning_internal.h"
#include "common/speed/speed_data.h"
#include "planning.pb.h"
#include "pnc_point.pb.h"
#include "scenario_config.pb.h"
#include "stage_config.pb.h"
#include "task_config.pb.h"

namespace deepway {
namespace planning {

class Stage {
 public:
  enum Status {
    UNKNOWN = 0,
    ERROR = 1,
    READY = 2,
    PROCESSING = 3,
    NEXT = 4,
    FINISHED = 5,
  };

 public:
  Stage() = delete;
  virtual ~Stage() = default;

  Stage(const pnc::StageConfig& config, 
        const std::shared_ptr<PlanningInternal>& internal);

  virtual Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
    (void)adc_trajectory;
    if (frame == nullptr) {
      return Status::ERROR;
    }
    
    internal_->mutable_planning_status()->mutable_scenario_status()
        ->set_stage_type(config_.stage_type());
    return Status::PROCESSING;
  }

  pnc::StageType stage_type() const {
    return config_.stage_type();
  }

  Status status() const {
    return status_;
  }

  pnc::StageType next_stage_type() const {
    return next_stage_type_;
  }

  const std::string& name() const {
    return name_;
  }

  void SetScenarioConfig(
      const pnc::ScenarioConfig* const scenario_config) {
    scenario_config_ = scenario_config;
  }

 protected:
  bool ProcessTaskOnReferenceLine(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
      Frame* frame);

  bool ProcessTaskOnInteractive(Frame* frame);

  bool ProcessTaskOnOpenSpace(Frame* frame);

  void RecordDebugInfo(
      std::shared_ptr<ReferenceLineInfo> reference_line_info,
      const std::string& name, 
      const double time_diff_ms);

  virtual Status FinishScenario();
  
  // must be override when eudm planning, return error if not
  virtual bool SelectPlannedTrajectory(
      Frame* frame, DiscretizedTrajectory* const adc_trajectory);

 protected:
  std::string name_;
  pnc::StageConfig config_;
  const pnc::ScenarioConfig* scenario_config_ = nullptr;
  Status status_ = Status::UNKNOWN;
  std::map<pnc::TaskType, std::shared_ptr<Task>> task_map_;
  std::vector<std::shared_ptr<Task>> task_list_;
  pnc::StageType next_stage_type_;
  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_STAGE_H_