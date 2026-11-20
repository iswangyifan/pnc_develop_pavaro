#include "support/a_replay_stepper.h"

#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

bool AReplayStepper::Init(const std::string& record) {
  if (!PlanningTestEnv::InitFlags()) {
    return false;
  }
  if (!record_.Load(PlanningTestEnv::DataPath(record))) {
    return false;
  }
  tick_ = record_.start_ns();
  next_ = 0;
  PlanningTestEnv::SetSimTimeNs(tick_);
  planning_ = std::make_unique<Planning>();
  return planning_->Init(PlanningTestEnv::PlanningConfigPath());
}

bool AReplayStepper::Step(const Mutator& mutate, ADCTrajectory* trajectory) {
  constexpr uint64_t kCycleNs = 100000000;
  const auto& messages = record_.messages();
  for (; next_ < messages.size() && messages[next_].t_ns <= tick_; ++next_) {
    PlanningTestEnv::SetSimTimeNs(messages[next_].t_ns);
    feeder_.Feed(messages[next_].topic, messages[next_].payload);
  }
  PlanningTestEnv::SetSimTimeNs(tick_);
  if (mutate) {
    mutate(feeder_.mutable_local_view());
  }
  const bool ok = planning_->Process(feeder_.local_view(), trajectory);
  feeder_.AfterProcess();
  tick_ += kCycleNs;
  return ok;
}

bool AReplayStepper::Advance(int n) {
  bool ok = true;
  for (int i = 0; i < n && has_more(); ++i) {
    ADCTrajectory trajectory;
    ok = Step(&trajectory);
  }
  return ok;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
