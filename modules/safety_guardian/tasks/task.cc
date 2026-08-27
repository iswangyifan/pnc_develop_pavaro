/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

Task::Task(const std::shared_ptr<DependencyInjector>& injector)
    : injector_(injector) {}

}  // namespace safety_guardian
}  // namespace deepway
