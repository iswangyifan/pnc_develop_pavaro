#include "support/scn2_view.h"

#include "support/local_view_feeder.h"
#include "support/planning_test_env.h"
#include "support/replay_record.h"

namespace deepway {
namespace planning {
namespace test {

bool Scn2View::Capture(const std::string& record, int frame, LocalView* out) {
  if (out == nullptr || frame < 0) {
    return false;
  }
  if (!PlanningTestEnv::InitFlags()) {
    return false;
  }
  ReplayRecord stored;
  if (!stored.Load(PlanningTestEnv::DataPath(record))) {
    return false;
  }
  constexpr uint64_t kCycleNs = 100000000;
  const uint64_t tick = stored.start_ns() + kCycleNs * static_cast<uint64_t>(frame);
  if (tick > stored.end_ns()) {
    return false;
  }
  LocalViewFeeder feeder;
  for (const auto& message : stored.messages()) {
    if (message.t_ns > tick) {
      break;
    }
    PlanningTestEnv::SetSimTimeNs(message.t_ns);
    if (!feeder.Feed(message.topic, message.payload)) {
      return false;
    }
  }
  PlanningTestEnv::SetSimTimeNs(tick);
  *out = feeder.local_view();
  return out->localization != nullptr && out->em_lanes != nullptr;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
