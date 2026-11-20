#ifndef PLANNING_TEST_SUPPORT_A_REPLAY_STEPPER_H_
#define PLANNING_TEST_SUPPORT_A_REPLAY_STEPPER_H_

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

// Frame-by-frame variant of PlanningReplayRunner: the caller edits the
// LocalView between feeding recorded inputs and Planning::Process, to build
// abnormal inputs (missing fields, HNP states, EPB, ...).
class AReplayStepper {
 public:
  using Mutator = std::function<void(LocalView*)>;

  bool Init(const std::string& record);

  // Feeds messages up to the next 100 ms tick, applies `mutate` to the
  // LocalView, runs Process. Returns Process' result.
  bool Step(const Mutator& mutate, ADCTrajectory* trajectory);
  bool Step(ADCTrajectory* trajectory) { return Step(nullptr, trajectory); }
  // Runs n plain frames; returns the last Process result.
  bool Advance(int n);

  bool has_more() const { return tick_ <= record_.end_ns(); }
  double now() const { return static_cast<double>(tick_) * 1e-9; }
  LocalViewFeeder* feeder() { return &feeder_; }
  Planning* planning() { return planning_.get(); }
  const ReplayRecord& record() const { return record_; }

 private:
  ReplayRecord record_;
  LocalViewFeeder feeder_;
  std::unique_ptr<Planning> planning_;
  uint64_t tick_ = 0;
  size_t next_ = 0;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_A_REPLAY_STEPPER_H_
