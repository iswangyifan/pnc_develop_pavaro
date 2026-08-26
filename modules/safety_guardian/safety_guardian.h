/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_SAFETY_GUARDIAN_H_
#define SAFETY_GUARDIAN_SAFETY_GUARDIAN_H_

#include <memory>
#include <string>
#include <vector>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "common/input/input_snapshot.h"
#include "common/config/safety_guardian_config.h"
#include "common/permission/control_permission.h"
#include "diagnosis/safety_diagnosis.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class SafetyGuardian {
 public:
  SafetyGuardian() = default;
  ~SafetyGuardian() = default;

  bool Init(const std::string& config_file_path = "");
  // Explicit-snapshot entry: runtime/replay callers pass the latest
  // input bundle copied from ROS callbacks or offline data.
  bool Process(const InputSnapshot& input_snapshot, GuardianOutput* output);
  bool has_last_frame() const { return has_last_frame_; }
  const Frame& last_frame() const { return last_frame_; }
  const SafetyGuardianConfig* config() const;

 private:
  bool RunOnce(const InputSnapshot& input_snapshot, GuardianOutput* output);
  bool BuildFrame(const InputSnapshot& input_snapshot, Frame* frame);
  void UpdateInputHealth(const InputSnapshot& input_snapshot,
                         double timestamp_sec, Frame* frame) const;
  bool UpdateControlPermission(Frame* frame);
  void UpdateSafetyCoDriverActionSnapshot(
      Frame* frame, const GuardianOutput& output) const;
  bool ApplyOutputGuards(const Frame& frame, GuardianOutput* output) const;
  void UpdateGuardianState(const Frame& frame, GuardianOutput* output);
  void UpdateSafetyCoDriverFinalOutput(const GuardianOutput& output,
                                       Frame* frame) const;

 private:
  std::shared_ptr<DependencyInjector> injector_;
  std::vector<std::shared_ptr<Task>> stages_;
  SafetyDiagnosis diagnosis_;
  ControlPermissionStateMachine control_permission_state_machine_;
  Frame last_frame_;
  bool has_last_frame_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_SAFETY_GUARDIAN_H_
