#include "support/planning_replay_runner.h"

#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

bool PlanningReplayRunner::Init(const std::string& record) {
  if (!PlanningTestEnv::InitFlags()) {
    return false;
  }
  if (!record_.Load(PlanningTestEnv::DataPath(record))) {
    return false;
  }
  PlanningTestEnv::SetSimTimeNs(record_.start_ns());
  planning_ = std::make_unique<Planning>();
  return planning_->Init(PlanningTestEnv::PlanningConfigPath());
}

int PlanningReplayRunner::Run(const FrameCallback& on_frame, int max_frames) {
  constexpr uint64_t kCycleNs = 100000000;
  const auto& messages = record_.messages();
  size_t next = 0;
  int frames = 0;
  for (uint64_t tick = record_.start_ns(); tick <= record_.end_ns();
       tick += kCycleNs) {
    if (max_frames >= 0 && frames >= max_frames) {
      break;
    }
    // Callbacks see the clock at receive time.
    for (; next < messages.size() && messages[next].t_ns <= tick; ++next) {
      PlanningTestEnv::SetSimTimeNs(messages[next].t_ns);
      feeder_.Feed(messages[next].topic, messages[next].payload);
    }
    PlanningTestEnv::SetSimTimeNs(tick);
    ADCTrajectory trajectory;
    planning_->Process(feeder_.local_view(), &trajectory);
    feeder_.AfterProcess();
    if (on_frame) {
      FrameResult result;
      result.index = frames;
      result.t = static_cast<double>(tick) * 1e-9;
      result.trajectory = &trajectory;
      result.local_view = &feeder_.local_view();
      on_frame(result);
    }
    ++frames;
  }
  return frames;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
