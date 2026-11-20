#ifndef PLANNING_TEST_SUPPORT_D_REPLAY_DRIVER_H_
#define PLANNING_TEST_SUPPORT_D_REPLAY_DRIVER_H_

#include <functional>
#include <memory>
#include <string>

#include "planning.h"
#include "planning.pb.h"
#include "support/local_view_feeder.h"
#include "support/planning_test_env.h"
#include "support/replay_record.h"

namespace deepway {
namespace planning {
namespace test {

// Open-loop replay like PlanningReplayRunner, but a hook may edit the
// LocalView right before each Planning::Process (HNP status, platoon state...).
class DReplayDriver {
 public:
  using Hook = std::function<void(int frame, double t, LocalView* view)>;
  using Observer = std::function<void(int frame, double t, const ADCTrajectory& traj)>;

  bool Init(const std::string& record) {
    if (!PlanningTestEnv::InitFlags() ||
        !record_.Load(PlanningTestEnv::DataPath(record))) {
      return false;
    }
    PlanningTestEnv::SetSimTimeNs(record_.start_ns());
    planning_ = std::make_unique<Planning>();
    return planning_->Init(PlanningTestEnv::PlanningConfigPath());
  }

  // Runs frames [next_frame, next_frame + count); returns frames run.
  int Run(int count, const Hook& before, const Observer& after) {
    constexpr uint64_t kCycleNs = 100000000;
    const auto& messages = record_.messages();
    int run = 0;
    for (; run < count; ++run) {
      const uint64_t tick = record_.start_ns() + kCycleNs * next_frame_;
      if (tick > record_.end_ns()) {
        break;
      }
      for (; next_msg_ < messages.size() && messages[next_msg_].t_ns <= tick;
           ++next_msg_) {
        PlanningTestEnv::SetSimTimeNs(messages[next_msg_].t_ns);
        feeder_.Feed(messages[next_msg_].topic, messages[next_msg_].payload);
      }
      PlanningTestEnv::SetSimTimeNs(tick);
      const double t = static_cast<double>(tick) * 1e-9;
      if (before) {
        before(next_frame_, t, feeder_.mutable_local_view());
      }
      ADCTrajectory trajectory;
      planning_->Process(feeder_.local_view(), &trajectory);
      feeder_.AfterProcess();
      if (after) {
        after(next_frame_, t, trajectory);
      }
      ++next_frame_;
    }
    return run;
  }

  int next_frame() const { return next_frame_; }
  LocalViewFeeder* feeder() { return &feeder_; }
  const ReplayRecord& record() const { return record_; }

 private:
  ReplayRecord record_;
  LocalViewFeeder feeder_;
  std::unique_ptr<Planning> planning_;
  int next_frame_ = 0;
  size_t next_msg_ = 0;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_D_REPLAY_DRIVER_H_
