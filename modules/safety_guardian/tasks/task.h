/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_TASK_H_
#define SAFETY_GUARDIAN_TASKS_TASK_H_

#include <memory>
#include <string>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"

namespace deepway {
namespace safety_guardian {

class Task {
 public:
  explicit Task(const std::shared_ptr<DependencyInjector>& injector);
  virtual ~Task() = default;

  virtual bool Init() = 0;
  virtual void Reset() = 0;
  virtual bool Execute(Frame* frame, GuardianOutput* output) = 0;

  const std::string& name() const { return name_; }

 protected:
  std::string name_;
  std::shared_ptr<DependencyInjector> injector_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_TASK_H_
