/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_STAGES_RESPONSE_ACTION_TASK_H_
#define SAFETY_GUARDIAN_TASKS_STAGES_RESPONSE_ACTION_TASK_H_

#include <memory>

#include "tasks/stages/stage_pipeline.h"

namespace deepway {
namespace safety_guardian {

class ResponseActionTask : public Task {
 public:
  explicit ResponseActionTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~ResponseActionTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  StagePipeline pipeline_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_STAGES_RESPONSE_ACTION_TASK_H_
