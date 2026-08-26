/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_RISK_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_RISK_TASK_H_

#include <memory>

#include "tasks/stages/stage_pipeline.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class ClassifiedRiskTask : public Task {
 public:
  explicit ClassifiedRiskTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~ClassifiedRiskTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  StagePipeline pipeline_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_RISK_TASK_H_
