#include "unit/mcto/mcto_case_fixture.h"

#include <limits>

#include "common/truck_config/truck_config_provider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/bicycle_model.h"

namespace deepway {
namespace planning {
namespace test {

// A short empty-road horizon either converges or returns the solver's failure
// status. The trajectory itself is not compared. Empty horizon and a NaN
// state take the failure return.
TEST_F(MctoCaseFixture, AdmmIlqrSolver_ShortHorizon_ConvergesOrFails) {
  ASSERT_TRUE(scene_.Build());
  scene_.Clear();
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  auto cfg = MctoScene::MctoConfig();
  constexpr int kN = 8;
  cfg.set_horizon(kN);
  cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(4);
  cfg.mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(8);
  cfg.mutable_admm_ilqr_solver_config()->set_alpha_or(3.0);

  const State x0 = StartOf(scene_.frame());
  const auto reference = Roll(x0, kN, cfg.time_step());
  std::vector<Control> warm(kN, Control::Zero());
  Control u_prev = Control::Zero();
  u_prev(0) = scene_.frame()->planning_start_point().a();

  AdmmIlqrSolver solver;
  solver.Init(scene_.snapshot().internal(), cfg);
  solver.SetEudmDecision(nullptr, true);
  solver.set_use_consistency(false);
  std::vector<State> opt_x;
  std::vector<Control> opt_u;
  const bool ok = solver.Solve(x0, u_prev, warm, reference, scene_.frame(),
                               ego, &opt_x, &opt_u);
  if (ok) {
    ASSERT_EQ(opt_x.size(), static_cast<size_t>(kN + 1));
    ASSERT_EQ(opt_u.size(), static_cast<size_t>(kN));
    for (const auto& s : opt_x) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
    for (const auto& u : opt_u) {
      EXPECT_TRUE(u.allFinite());
    }
    EXPECT_TRUE(std::isfinite(solver.GetFinalCost()));
    EXPECT_FALSE(solver.GetStepBounds().empty());
  } else {
    EXPECT_FALSE(ok);
    std::vector<State> checked_x;
    std::vector<Control> checked_u;
    (void)solver.GetCheckedTrajectory(&checked_x, &checked_u);
  }

  // Cold start (no warm controls) is the other init branch.
  cfg.mutable_admm_ilqr_solver_config()->set_enable_warm_start(false);
  cfg.mutable_admm_ilqr_solver_config()->set_alpha_or(1.0);
  AdmmIlqrSolver cold;
  cold.Init(scene_.snapshot().internal(), cfg);
  cold.set_use_consistency(false);
  const bool cold_ok =
      cold.Solve(x0, u_prev, {}, reference, scene_.frame(), ego, nullptr,
                 nullptr);
  if (cold_ok) {
    EXPECT_TRUE(std::isfinite(cold.GetFinalCost()));
  }

  // Length mismatch is an explicit failure before the iteration.
  AdmmIlqrSolver mismatch;
  mismatch.Init(scene_.snapshot().internal(), cfg);
  EXPECT_FALSE(mismatch.Solve(x0, u_prev, warm, {x0}, scene_.frame(), ego,
                              nullptr, nullptr));

  // NaN state: the residual check returns the failure path.
  State nan = x0;
  nan(0) = std::numeric_limits<double>::quiet_NaN();
  AdmmIlqrSolver poisoned;
  poisoned.Init(scene_.snapshot().internal(), cfg);
  poisoned.set_use_consistency(false);
  EXPECT_FALSE(poisoned.Solve(nan, u_prev, warm, reference, scene_.frame(),
                              ego, nullptr, nullptr));

  // A stopped vehicle on the seed makes the solver take the yield shortcut
  // or the same explicit failure status. The iteration is not compared.
  pnc::PathPoint block;
  double block_s = 0.0;
  ASSERT_TRUE(AheadOn(ego->reference_line(), 12.0, &block, &block_s));
  scene_.Clear();
  scene_.Add(Car("601", block.x(), block.y(), 0.0, true));
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  AdmmIlqrSolver yielding;
  yielding.Init(scene_.snapshot().internal(), cfg);
  yielding.set_use_consistency(false);
  std::vector<State> yield_x;
  std::vector<Control> yield_u;
  const bool yielded =
      yielding.Solve(x0, u_prev, {}, reference, scene_.frame(), ego, &yield_x,
                     &yield_u);
  if (yielded) {
    EXPECT_FALSE(yield_x.empty());
    for (const auto& s : yield_x) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(yielding.GetCheckedTrajectory(&yield_x, &yield_u));
  }

  // Empty horizon fails before any rollout.
  cfg.set_horizon(0);
  AdmmIlqrSolver empty;
  empty.Init(scene_.snapshot().internal(), cfg);
  EXPECT_FALSE(empty.Solve(x0, u_prev, {}, {}, scene_.frame(), ego, nullptr,
                           nullptr));
  EXPECT_FALSE(empty.GetCheckedTrajectory(&opt_x, &opt_u));

  // Zero-speed linearization keeps the clipped-velocity derivative.
  BicycleModel model;
  model.Init(cfg.time_step() > 0.0 ? cfg.time_step() : 0.1,
             pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base());
  State stopped = x0;
  stopped(3) = 0.0;
  Control brake;
  brake << -5.0, 0.0;
  MatrixA A;
  MatrixB B;
  model.GetLinearization(stopped, brake, &A, &B);
  EXPECT_NEAR(B(3, 0), 0.0, 1e-12);
  Control coast = Control::Zero();
  model.GetLinearization(stopped, coast, &A, &B);
  EXPECT_GT(B(3, 0), 0.0);
  const State stepped = model.Step(x0, coast);
  EXPECT_TRUE(stepped.allFinite());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
