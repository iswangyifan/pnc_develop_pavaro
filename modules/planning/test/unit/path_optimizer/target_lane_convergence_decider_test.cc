#include <cmath>
#include <string>

#include "gtest/gtest.h"
#include "support/planning_test_env.h"
#include "tasks/optimizers/path_optimizer/target_lane_convergence_decider.h"

namespace deepway {
namespace planning {
namespace test {

class TargetLaneConvergenceDeciderTest : public ::testing::Test {
 protected:
  static TargetLaneConvergenceDecider::Input Base(const std::string& id) {
    TargetLaneConvergenceDecider::Input input;
    input.current_reference_line_id = id;
    input.projected_l = 0.4;
    input.theta_error = -0.2;
    input.kappa = 0.05;
    input.speed = 10.0;
    return input;
  }
};

TEST_F(TargetLaneConvergenceDeciderTest, SwitchModes_MatchClosingAndCurvature) {
  PlanningTestEnv::SetSimTime(1000.0);
  TargetLaneConvergenceDecider decider;
  const auto first = decider.Update(Base("45"));
  EXPECT_FALSE(first.reference_line_switched);
  EXPECT_EQ(first.mode, TargetLaneConvergenceMode::NONE);

  // Closing, short TLC, curvature sign matches a positive offset.
  const auto rapid = decider.Update(Base("44"));
  EXPECT_TRUE(rapid.reference_line_switched);
  EXPECT_EQ(rapid.mode, TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE);
  EXPECT_TRUE(rapid.active);
  EXPECT_GT(rapid.l_convergence_rate, 0.0);

  // Same line inside the hold window keeps the rapid result.
  PlanningTestEnv::SetSimTime(1000.4);
  const auto held = decider.Update(Base("44"));
  EXPECT_FALSE(held.reference_line_switched);
  EXPECT_EQ(held.mode, TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE);
  EXPECT_TRUE(held.active);

  PlanningTestEnv::SetSimTime(1002.0);
  auto guided = Base("45");
  guided.theta_error = -0.05;
  guided.speed = 1.0;
  guided.kappa = 0.0;
  const auto guided_result = decider.Update(guided);
  EXPECT_TRUE(guided_result.reference_line_switched);
  EXPECT_EQ(guided_result.mode,
            TargetLaneConvergenceMode::GUIDED_CONVERGENCE_MODE);

  auto damped = Base("44");
  damped.theta_error = 0.2;
  const auto damped_result = decider.Update(damped);
  EXPECT_EQ(damped_result.mode,
            TargetLaneConvergenceMode::DAMPED_CONVERGENCE_MODE);
  EXPECT_FALSE(damped_result.closing);
}

TEST_F(TargetLaneConvergenceDeciderTest, InvalidOrEmptyId_StaysInactive) {
  TargetLaneConvergenceDecider decider;
  auto invalid = Base("45");
  decider.Update(invalid);
  invalid.current_reference_line_id = "44";
  invalid.speed = std::nan("");
  const auto rejected = decider.Update(invalid);
  EXPECT_EQ(rejected.mode, TargetLaneConvergenceMode::NONE);
  EXPECT_FALSE(rejected.active);

  auto blank = Base("");
  const auto ignored = decider.Update(blank);
  EXPECT_FALSE(ignored.reference_line_switched);

  // Each non-finite field fails the input check on its own.
  for (int field = 0; field < 4; ++field) {
    auto bad = Base("44");
    if (field == 0) {
      bad.projected_l = std::nan("");
    } else if (field == 1) {
      bad.stitching_frenet_l = std::nan("");
    } else if (field == 2) {
      bad.theta_error = std::nan("");
    } else {
      bad.kappa = std::nan("");
    }
    const auto result = decider.Update(bad);
    EXPECT_EQ(result.mode, TargetLaneConvergenceMode::NONE);
  }

  // Negative offset matches a negative curvature.
  auto opposite = Base("45");
  opposite.projected_l = -0.4;
  opposite.theta_error = 0.2;
  opposite.kappa = -0.05;
  const auto opposite_result = decider.Update(opposite);
  EXPECT_TRUE(opposite_result.reference_line_switched);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
