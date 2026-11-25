#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"

namespace deepway {
namespace planning {
namespace test {

// Points that never set curvature take the no-kappa interpolation side.
TEST(MctoPursuit, NoKappaPath_StillSteers) {
  PurePursuitController pursuit;
  ASSERT_TRUE(pursuit.Init(4.0, 0.5, 6.0, true));
  std::vector<pnc::PathPoint> path;
  for (int i = 0; i < 20; ++i) {
    pnc::PathPoint pt;
    pt.set_x(i * 2.0);
    pt.set_y(0.2 * i);
    pt.set_theta(0.0);
    pt.set_s(i * 2.0);
    path.push_back(pt);
  }
  Eigen::Vector4d state;
  state << 0.0, 0.5, 0.0, 8.0;
  double steer = 0.0;
  ASSERT_TRUE(pursuit.ComputeControlCommand(path, state, &steer));
  EXPECT_TRUE(std::isfinite(steer));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
