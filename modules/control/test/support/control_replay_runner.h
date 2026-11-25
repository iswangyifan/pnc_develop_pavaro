/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RUNNER_H_
#define CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RUNNER_H_

#include <functional>
#include <memory>
#include <string>

#include "control.h"
#include "support/control_local_view_feeder.h"
#include "support/control_replay_record.h"

namespace deepway {
namespace control {
namespace test {

class ControlReplayRunner {
 public:
  struct FrameResult {
    int index = 0;
    double t = 0.0;
    const LocalView* local_view = nullptr;
    const ControlCommand* control_command = nullptr;
  };
  using FrameCallback = std::function<void(const FrameResult&)>;

  bool Init(const std::string& record);
  int Run(const FrameCallback& on_frame, int max_frames = -1);

 private:
  ControlReplayRecord record_;
  ControlLocalViewFeeder feeder_;
  std::unique_ptr<Control> control_;
};

}  // namespace test
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RUNNER_H_
