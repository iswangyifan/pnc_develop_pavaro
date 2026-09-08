/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_SEARCH_SPACE_TASK_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_SEARCH_SPACE_TASK_H_

#include <cstddef>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class SearchSpaceTask : public Task {
 public:
  explicit SearchSpaceTask(const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  struct SideHold {
    bool latched_open = false;
    std::size_t consecutive_ok = 0;
    std::size_t consecutive_deny = 0;
  };

  void ResetHolds();
  void UpdateHold(bool raw_ok, std::size_t open_frames,
                  std::size_t close_frames, SideHold* hold);

  SideHold left_hold_;
  SideHold right_hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_SEARCH_SPACE_TASK_H_
