#include "tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.h"

#include <chrono>

#include "gtest/gtest.h"
#include "unit/mcto/pipeline/mcto_task_harness.h"

namespace deepway {
namespace planning {
namespace test {

TEST(MctoProbe, Timing) {
  MctoTaskHarness h;
  auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(h.Warmup("replay/l4_37376_lc_cancel.rec.gz", 20));
  auto t1 = std::chrono::steady_clock::now();
  ASSERT_TRUE(h.Snapshot());
  ASSERT_TRUE(h.RunEudm());
  std::cout << "futures=" << h.frame()->eudm_data()->opt_future_size()
            << " backup=" << h.frame()->eudm_data()->has_backup_future()
            << " ref=" << h.ref()->reference_line().id()
            << " ego_lane=" << h.frame()->ego_lane_id() << std::endl;
  pnc::TaskConfig config;
  ASSERT_TRUE(MctoTaskHarness::MctoConfig(&config));
  h.InitMcto(config);
  ASSERT_TRUE(h.RunMcto());
  auto t2 = std::chrono::steady_clock::now();
  std::cout << "warmup ms=" << std::chrono::duration<double, std::milli>(t1 - t0).count()
            << " task ms=" << std::chrono::duration<double, std::milli>(t2 - t1).count()
            << " path=" << h.ref()->path_data().planned_path().size()
            << " fallback=" << h.ref()->brake_risk_info().fallback << std::endl;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
