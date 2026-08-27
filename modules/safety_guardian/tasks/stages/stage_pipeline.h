/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_STAGES_STAGE_PIPELINE_H_
#define SAFETY_GUARDIAN_TASKS_STAGES_STAGE_PIPELINE_H_

#include <memory>
#include <string>
#include <vector>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class StagePipeline {
 public:
  StagePipeline() = default;

  void AddStep(const std::shared_ptr<Task>& task);
  bool Init();
  void Reset();
  bool Run(const std::string& stage_name, Frame* frame,
           GuardianOutput* output);

 private:
  std::vector<std::shared_ptr<Task>> children_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_STAGES_STAGE_PIPELINE_H_
