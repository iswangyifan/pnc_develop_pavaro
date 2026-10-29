/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_STAGES_RISK_ASSESSMENT_TASK_H_
#define SAFETY_GUARDIAN_TASKS_STAGES_RISK_ASSESSMENT_TASK_H_

#include <memory>

#include "common/risk/observer_emergency_confirm.h"
#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/stages/stage_pipeline.h"

namespace deepway {
namespace safety_guardian {

class RiskAssessmentTask : public Task {
 public:
  explicit RiskAssessmentTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~RiskAssessmentTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  StagePipeline pipeline_;
  AlarmOutputHold alarm_hold_;
  ObserverEmergencyConfirm observer_emergency_confirm_;
  // Edge state for observer_em_confirm AINFO (real-vehicle debug). Tracks the
  // OR of ego hazard lights and lead leader_veh_safe_stop_req.
  bool last_observer_confirm_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_STAGES_RISK_ASSESSMENT_TASK_H_
