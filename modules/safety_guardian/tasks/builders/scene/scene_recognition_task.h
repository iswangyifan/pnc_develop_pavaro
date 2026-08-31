/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_SCENE_SCENE_RECOGNITION_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_SCENE_SCENE_RECOGNITION_TASK_H_

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class SceneRecognitionTask : public Task {
 public:
  explicit SceneRecognitionTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_SCENE_SCENE_RECOGNITION_TASK_H_
