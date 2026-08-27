/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_TASK_TRACE_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_TASK_TRACE_DEBUG_H_

#include <cstddef>
#include <string>
#include <vector>

namespace deepway {
namespace safety_guardian {

struct TaskTraceDebug {
  std::string name;
  bool success = false;
  double duration_ms = 0.0;
  std::size_t evidence_count_before = 0;
  std::size_t evidence_count_after = 0;
  std::size_t selected_trajectory_count_before = 0;
  std::size_t selected_trajectory_count_after = 0;
  std::string risk_before;
  std::string risk_after;
  bool brake_before = false;
  bool brake_after = false;
  bool steer_before = false;
  bool steer_after = false;
  std::string summary;
};

using TaskTraceDebugList = std::vector<TaskTraceDebug>;

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_TASK_TRACE_DEBUG_H_
