/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "support/control_replay_runner.h"

#include "support/control_test_env.h"

namespace deepway {
namespace control {
namespace test {

bool ControlReplayRunner::Init(const std::string& record) {
  if (!ControlTestEnv::InitFlags()) {
    return false;
  }
  if (!record_.Load(ControlTestEnv::DataPath(record))) {
    return false;
  }
  ControlTestEnv::SetSimTimeNs(record_.start_ns());
  control_ = std::make_unique<Control>();
  return control_->Init(
      ControlTestEnv::ConfigPath("control/control.pb.txt"));
}

int ControlReplayRunner::Run(const FrameCallback& on_frame,
                             int max_frames) {
  constexpr uint64_t kCycleNs = 20000000;
  const auto& messages = record_.messages();
  size_t next = 0;
  int frames = 0;

  for (uint64_t tick = record_.start_ns(); tick <= record_.end_ns();
       tick += kCycleNs) {
    if (max_frames >= 0 && frames >= max_frames) {
      break;
    }
    for (; next < messages.size() && messages[next].t_ns <= tick; ++next) {
      ControlTestEnv::SetSimTimeNs(messages[next].t_ns);
      feeder_.Feed(messages[next].topic, messages[next].payload);
    }
    ControlTestEnv::SetSimTimeNs(tick);
    ControlCommand command;
    control_->Proc(feeder_.local_view(), &command);
    if (on_frame) {
      FrameResult result;
      result.index = frames;
      result.t = static_cast<double>(tick) * 1e-9;
      result.local_view = &feeder_.local_view();
      result.control_command = &command;
      on_frame(result);
    }
    ++frames;
  }
  return frames;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
