#ifndef PLANNING_TEST_SUPPORT_PLANNING_REPLAY_RUNNER_H_
#define PLANNING_TEST_SUPPORT_PLANNING_REPLAY_RUNNER_H_

#include <functional>
#include <memory>
#include <string>

#include "planning.h"
#include "planning.pb.h"
#include "support/local_view_feeder.h"
#include "support/replay_record.h"

namespace deepway {
namespace planning {
namespace test {

// In-process open-loop replay: feeds recorded inputs into LocalView and runs
// Planning::Process every 100 ms on the sim clock (like logsim -p).
class PlanningReplayRunner {
 public:
  struct FrameResult {
    int index = 0;
    double t = 0.0;  // bag time, seconds
    const ADCTrajectory* trajectory = nullptr;
    const LocalView* local_view = nullptr;
  };
  using FrameCallback = std::function<void(const FrameResult&)>;

  // Loads flags/configs and the record (path relative to test/data).
  bool Init(const std::string& record);

  // Runs frames until end of record or max_frames; returns frames run.
  int Run(const FrameCallback& on_frame, int max_frames = -1);

  const ReplayRecord& record() const { return record_; }
  LocalViewFeeder* feeder() { return &feeder_; }

 private:
  ReplayRecord record_;
  LocalViewFeeder feeder_;
  std::unique_ptr<Planning> planning_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_PLANNING_REPLAY_RUNNER_H_
