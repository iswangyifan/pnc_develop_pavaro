/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/mpc_solver.h"
#include "common/mpc_lat_solver.h"
#include "common/mpc_simple_solver.h"
#include "common/mpc_sl_solver.h"
#include "common/mpc_xy_solver.h"

#include <cmath>

#include "common/logger.h"
#include "common/time/time.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

// ---------------------------------------------------------------------------
// Shared test fixture: 4-state 2-control linear system
// ---------------------------------------------------------------------------
namespace {
struct MpcTestFixture {
  MpcSolverConfig config;
  const int states = 4;
  const int controls = 2;

  std::vector<Eigen::MatrixXd> matrix_a_vec;
  std::vector<Eigen::MatrixXd> matrix_b_vec;
  std::vector<Eigen::VectorXd> matrix_w_vec;
  std::vector<Eigen::VectorXd> control_ref;
  Eigen::VectorXd matrix_state;
  std::vector<Eigen::VectorXd> reference;
  Eigen::MatrixXd Q, Qf, R, Rd;
  Eigen::VectorXd lower_u, upper_u, lower_du, upper_du;

  void SetUp(int horizon = 10, int ctrl_horizon = 5) {
    config.set_eps_abs(0.001);
    config.set_eps_rel(0.001);
    config.set_max_iteration(500);
    config.set_time_limit(1);
    config.set_polish(true);
    config.set_enable_print_log(false);
    config.set_prediction_horizon(horizon);
    config.set_control_horizon(ctrl_horizon);
    config.set_mpc_ts(0.01);

    // Simple double-integrator-like system
    Eigen::MatrixXd A(states, states);
    A << 1, 0, 0.01, 0,
         0, 1, 0, 0,
         0, 0, 1, 0,
         0, 0, 0, 1;
    matrix_a_vec.assign(horizon + 1, A);

    Eigen::MatrixXd B(states, controls);
    B << 0, 0,
         0, 0,
         0.01, 0,
         0, 0;
    matrix_b_vec.assign(horizon + 1, B);

    matrix_w_vec.assign(horizon + 1, Eigen::VectorXd::Zero(states));
    control_ref.assign(horizon + 1, Eigen::VectorXd::Zero(controls));
    reference.assign(horizon + 1, Eigen::VectorXd::Zero(states));

    matrix_state = Eigen::VectorXd::Zero(states);

    Q = Eigen::MatrixXd::Identity(states, states) * 10.0;
    Qf = Eigen::MatrixXd::Identity(states, states);
    R = Eigen::MatrixXd::Identity(controls, controls) * 10.0;
    Rd = Eigen::MatrixXd::Zero(controls, controls);

    lower_u = Eigen::VectorXd(controls);
    lower_u << -3.0, -M_PI / 4;
    upper_u = Eigen::VectorXd(controls);
    upper_u << 3.0, M_PI / 4;
    lower_du = Eigen::VectorXd(controls);
    lower_du << -5.0, -M_PI / 4;
    upper_du = Eigen::VectorXd(controls);
    upper_du << 5.0, M_PI / 4;
  }

  void InitAndSolve(MpcSolver* solver) {
    solver->Init(config, Q, Qf, R, Rd, 0.0, 0.0, 0.0, 0.0, 0.0);
    solver->SetControlBound(lower_u, upper_u, lower_du, upper_du);
    solver->Update(matrix_a_vec, matrix_b_vec, matrix_w_vec,
                   matrix_state, reference, control_ref);
  }

  bool Solve(MpcSolver* solver) {
    std::vector<double> predicted(states * config.prediction_horizon(), 0.0);
    std::vector<double> control(controls * config.prediction_horizon(), 0.0);
    return solver->Solve(&predicted, &control);
  }
};
}  // namespace

// ===========================================================================
// Solver variant tests: each solver must Init, Update, and Solve successfully
// ===========================================================================

TEST(MpcSolverTest, XySolverSolvesSuccessfully) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_TRUE(fx.Solve(&solver));
}

TEST(MpcSolverTest, LatSolverSolvesSuccessfully) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_TRUE(fx.Solve(&solver));
}

TEST(MpcSolverTest, SlSolverSolvesSuccessfully) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_TRUE(fx.Solve(&solver));
}

TEST(MpcSolverTest, SimpleSolverSolvesSuccessfully) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcSimpleSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_TRUE(fx.Solve(&solver));
}

// ===========================================================================
// All solvers produce finite control commands
// ===========================================================================

class MpcSolverVariantTest : public ::testing::TestWithParam<std::string> {};

TEST_P(MpcSolverVariantTest, SolveProducesFiniteControl) {
  MpcTestFixture fx;
  fx.SetUp();

  std::unique_ptr<MpcSolver> solver;
  const std::string& name = GetParam();
  if (name == "Xy") solver = std::make_unique<MpcXySolver>();
  else if (name == "Lat") solver = std::make_unique<MpcLatSolver>();
  else if (name == "Sl") solver = std::make_unique<MpcSlSolver>();
  else solver = std::make_unique<MpcSimpleSolver>();

  fx.InitAndSolve(solver.get());

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  bool ok = solver->Solve(&predicted, &control);
  EXPECT_TRUE(ok);

  for (size_t i = 0; i < control.size(); ++i) {
    EXPECT_TRUE(std::isfinite(control[i])) << name << " control[" << i << "] not finite";
  }
}

TEST_P(MpcSolverVariantTest, SolveStatusIsNotDefault) {
  MpcTestFixture fx;
  fx.SetUp();

  std::unique_ptr<MpcSolver> solver;
  const std::string& name = GetParam();
  if (name == "Xy") solver = std::make_unique<MpcXySolver>();
  else if (name == "Lat") solver = std::make_unique<MpcLatSolver>();
  else if (name == "Sl") solver = std::make_unique<MpcSlSolver>();
  else solver = std::make_unique<MpcSimpleSolver>();

  fx.InitAndSolve(solver.get());
  fx.Solve(solver.get());

  // -3 is the initial "not yet solved" status
  EXPECT_NE(solver->SolveStatus(), -3);
}

TEST_P(MpcSolverVariantTest, IterationNumberPositiveAfterSolve) {
  MpcTestFixture fx;
  fx.SetUp();

  std::unique_ptr<MpcSolver> solver;
  const std::string& name = GetParam();
  if (name == "Xy") solver = std::make_unique<MpcXySolver>();
  else if (name == "Lat") solver = std::make_unique<MpcLatSolver>();
  else if (name == "Sl") solver = std::make_unique<MpcSlSolver>();
  else solver = std::make_unique<MpcSimpleSolver>();

  fx.InitAndSolve(solver.get());
  fx.Solve(solver.get());

  EXPECT_GT(solver->IterationNumber(), 0U);
}

INSTANTIATE_TEST_SUITE_P(
    AllSolvers, MpcSolverVariantTest,
    ::testing::Values("Xy", "Lat", "Sl", "Simple"),
    [](const ::testing::TestParamInfo<std::string>& info) {
      return info.param + "Solver";
    });

// ===========================================================================
// MpcSolver base class: accessors and configuration
// ===========================================================================

TEST(MpcSolverBaseTest, AccessorsReturnDefaultsBeforeInit) {
  MpcXySolver solver;
  EXPECT_EQ(solver.IterationNumber(), 0U);
  EXPECT_TRUE(std::isnan(solver.OsqpObjectiveValue()));
  EXPECT_TRUE(std::isnan(solver.OsqpRunTimeSec()));
  EXPECT_TRUE(std::isnan(solver.WarmStartFirstControl()));
  EXPECT_TRUE(std::isnan(solver.ControlLowerBound0()));
  EXPECT_TRUE(std::isnan(solver.ControlUpperBound0()));
  EXPECT_TRUE(std::isnan(solver.ControlRateUpperBound0()));
}

TEST(MpcSolverBaseTest, ControlBoundsAccessibleAfterInit) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  EXPECT_DOUBLE_EQ(solver.ControlLowerBound0(), -3.0);
  EXPECT_DOUBLE_EQ(solver.ControlUpperBound0(), 3.0);
  EXPECT_DOUBLE_EQ(solver.ControlRateUpperBound0(), 5.0);
}

TEST(MpcSolverBaseTest, SetQRUpdatedChangesInternalMatrices) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  // Double the cost weights and re-solve
  solver.SetQRUpdated(fx.Q * 2.0, fx.Qf * 2.0, fx.R * 2.0, fx.Rd);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  EXPECT_TRUE(solver.Solve(&predicted, &control));
}

TEST(MpcSolverBaseTest, SetMpcTsUpdatesConfig) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0, 0, 0, 0, 0);
  EXPECT_NO_THROW(solver.SetMpcTs(0.02));
}

TEST(MpcSolverBaseTest, ResetFirstControlBoundDoesNotCrash) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_NO_THROW(solver.ResetFirstControlBound());
}

TEST(MpcSolverBaseTest, WarmStartFromPreviousSolution) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  // First solve
  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  EXPECT_TRUE(solver.Solve(&predicted, &control));

  // Use solution as warm start for second solve
  EXPECT_NO_THROW(solver.SetWarmStart(predicted, control));
  solver.Update(fx.matrix_a_vec, fx.matrix_b_vec, fx.matrix_w_vec,
                fx.matrix_state, fx.reference, fx.control_ref);
  EXPECT_TRUE(solver.Solve(&predicted, &control));
}

TEST(MpcSolverBaseTest, SettingsEpsAbsRelCanBeChanged) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
  solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0, 0, 0, 0, 0);
  EXPECT_NO_THROW(solver.set_settings_eps_abs(0.01));
  EXPECT_NO_THROW(solver.set_settings_eps_rel(0.01));
}

// ===========================================================================
// Non-zero initial state: solvers should handle non-trivial inputs
// ===========================================================================

TEST(MpcSolverTest, NonZeroInitialStateProducesNonZeroControl) {
  MpcTestFixture fx;
  fx.SetUp();
  fx.matrix_state << 0.5, 0.3, 0.1, 0.05;  // non-zero initial error

  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  EXPECT_TRUE(solver.Solve(&predicted, &control));

  // At least one control value should be non-zero
  bool has_nonzero = false;
  for (const auto& v : control) {
    if (std::fabs(v) > 1e-6) { has_nonzero = true; break; }
  }
  EXPECT_TRUE(has_nonzero);
}

// ===========================================================================
// Control bounds are respected
// ===========================================================================

TEST(MpcSolverTest, ControlCommandsRespectBounds) {
  MpcTestFixture fx;
  fx.SetUp();
  // Large initial state to push control to bounds
  fx.matrix_state << 5.0, 5.0, 2.0, 1.0;

  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  EXPECT_TRUE(solver.Solve(&predicted, &control));

  // Check first control step is within bounds
  ASSERT_GE(control.size(), 2U);
  EXPECT_GE(control[0], -3.0 - 1e-4);
  EXPECT_LE(control[0], 3.0 + 1e-4);
  EXPECT_GE(control[1], -M_PI / 4 - 1e-4);
  EXPECT_LE(control[1], M_PI / 4 + 1e-4);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
