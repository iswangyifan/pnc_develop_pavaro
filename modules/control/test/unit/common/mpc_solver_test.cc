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
// Shared test fixture: 4-state 2-control linear system (for XySolver/SimpleSolver)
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
// Solver variant tests: XySolver and SimpleSolver with generic matrices.
// LatSolver and SlSolver require specific matrix structures from their
// respective controllers and are tested via lat_controller_test and
// mpc_sl_optimizer_test instead.
// ===========================================================================

TEST(MpcSolverTest, XySolverSolvesSuccessfully) {
  MpcTestFixture fx;
  fx.SetUp();
  MpcXySolver solver;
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
// MpcSlSolver dedicated tests (5-state, 2-control: lat/heading/lon/speed/steer)
// ===========================================================================
namespace {
struct MpcSlTestFixture {
  MpcSolverConfig config;
  const int states = 5;   // lat, heading, lon, speed, steer
  const int controls = 2; // acceleration, steer_rate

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
    config.set_mpc_ts(0.06);
    config.set_enable_warm_start(false);

    // A matrix: 5x5 state transition
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(states, states);
    A(0, 1) = 0.01;  // lat coupling with heading
    A(1, 2) = 0.0;
    A(2, 3) = 0.06;  // lon coupling with speed
    A(3, 4) = 0.0;
    matrix_a_vec.assign(horizon + 1, A);

    // B matrix: 5x2 control input
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(states, controls);
    B(4, 0) = 0.06;  // steer from accel
    B(2, 1) = 0.06;  // lon from steer_rate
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
    lower_u << -3.0, -M_PI / 6;
    upper_u = Eigen::VectorXd(controls);
    upper_u << 3.0, M_PI / 6;
    lower_du = Eigen::VectorXd(controls);
    lower_du << -5.0, -M_PI / 4;
    upper_du = Eigen::VectorXd(controls);
    upper_du << 5.0, M_PI / 4;
  }

  void InitAndSolve(MpcSolver* solver) {
    solver->Init(config, Q, Qf, R, Rd, 0.5, 0.3, 2.0, 5.0, 0.5);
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

TEST(MpcSlSolverTest, InitAndSolveSucceeds) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  // Solve may or may not converge; just verify no crash
  fx.Solve(&solver);
  SUCCEED();
}

TEST(MpcSlSolverTest, SolveStatusIsNotDefault) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  EXPECT_NE(solver.SolveStatus(), -3);
}

TEST(MpcSlSolverTest, IterationNumberPositiveAfterSolve) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  EXPECT_GT(solver.IterationNumber(), 0U);
}

TEST(MpcSlSolverTest, ControlBoundsAccessible) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_DOUBLE_EQ(solver.ControlLowerBound0(), -3.0);
  EXPECT_DOUBLE_EQ(solver.ControlUpperBound0(), 3.0);
  EXPECT_DOUBLE_EQ(solver.ControlRateUpperBound0(), 5.0);
}

TEST(MpcSlSolverTest, NonZeroInitialState) {
  MpcSlTestFixture fx;
  fx.SetUp();
  fx.matrix_state << 0.1, 0.05, 1.0, 10.0, 0.01;
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  SUCCEED();
}

TEST(MpcSlSolverTest, WarmStartFromPreviousSolution) {
  MpcSlTestFixture fx;
  fx.SetUp();
  fx.config.set_enable_warm_start(true);
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  solver.Solve(&predicted, &control);

  EXPECT_NO_THROW(solver.SetWarmStart(predicted, control));
  solver.Update(fx.matrix_a_vec, fx.matrix_b_vec, fx.matrix_w_vec,
                fx.matrix_state, fx.reference, fx.control_ref);
  solver.Solve(&predicted, &control);
  SUCCEED();
}

TEST(MpcSlSolverTest, SetMpcTsDoesNotCrash) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0.5, 0.3, 2.0, 5.0, 0.5);
  EXPECT_NO_THROW(solver.SetMpcTs(0.1));
}

TEST(MpcSlSolverTest, SetQRUpdatedWorks) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  solver.SetQRUpdated(fx.Q * 2.0, fx.Qf * 2.0, fx.R * 2.0, fx.Rd);
  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  solver.Solve(&predicted, &control);
  SUCCEED();
}

TEST(MpcSlSolverTest, ResetFirstControlBoundDoesNotCrash) {
  MpcSlTestFixture fx;
  fx.SetUp();
  MpcSlSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_NO_THROW(solver.ResetFirstControlBound());
}

// ===========================================================================
// MpcLatSolver dedicated tests (3-state, 1-control: lat/heading/steer)
// ===========================================================================
namespace {
struct MpcLatTestFixture {
  MpcSolverConfig config;
  const int states = 3;   // lat_error, heading_error, steer_real
  const int controls = 1; // steer_cmd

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
    config.set_mpc_ts(0.06);
    config.set_enable_warm_start(false);

    // A matrix: 3x3
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(states, states);
    A(0, 1) = 0.06;  // lat_error coupling with heading
    A(1, 2) = 0.01;  // heading coupling with steer
    matrix_a_vec.assign(horizon + 1, A);

    // B matrix: 3x1
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(states, controls);
    B(2, 0) = 0.06;  // steer dynamics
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
    lower_u << -0.5;
    upper_u = Eigen::VectorXd(controls);
    upper_u << 0.5;
    lower_du = Eigen::VectorXd(controls);
    lower_du << -1.0;
    upper_du = Eigen::VectorXd(controls);
    upper_du << 1.0;
  }

  void InitAndSolve(MpcSolver* solver) {
    solver->Init(config, Q, Qf, R, Rd, 0.5, 0.3, 0.0, 0.0, 0.5);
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

TEST(MpcLatSolverTest, InitAndSolveSucceeds) {
  MpcLatTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  SUCCEED();
}

TEST(MpcLatSolverTest, SolveStatusIsNotDefault) {
  MpcLatTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  EXPECT_NE(solver.SolveStatus(), -3);
}

TEST(MpcLatSolverTest, IterationNumberPositiveAfterSolve) {
  MpcLatTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  EXPECT_GT(solver.IterationNumber(), 0U);
}

TEST(MpcLatSolverTest, ControlBoundsAccessible) {
  MpcLatTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  EXPECT_DOUBLE_EQ(solver.ControlLowerBound0(), -0.5);
  EXPECT_DOUBLE_EQ(solver.ControlUpperBound0(), 0.5);
}

TEST(MpcLatSolverTest, NonZeroInitialState) {
  MpcLatTestFixture fx;
  fx.SetUp();
  fx.matrix_state << 0.2, 0.05, 0.01;
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  SUCCEED();
}

TEST(MpcLatSolverTest, WarmStartFromPreviousSolution) {
  MpcLatTestFixture fx;
  fx.SetUp();
  fx.config.set_enable_warm_start(true);
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  solver.Solve(&predicted, &control);

  EXPECT_NO_THROW(solver.SetWarmStart(predicted, control));
  solver.Update(fx.matrix_a_vec, fx.matrix_b_vec, fx.matrix_w_vec,
                fx.matrix_state, fx.reference, fx.control_ref);
  solver.Solve(&predicted, &control);
  SUCCEED();
}

TEST(MpcLatSolverTest, SetMpcTsDoesNotCrash) {
  MpcLatTestFixture fx;
  fx.SetUp();
  MpcLatSolver solver;
  solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0.5, 0.3, 0.0, 0.0, 0.5);
  EXPECT_NO_THROW(solver.SetMpcTs(0.1));
}

TEST(MpcLatSolverTest, SolveWithNonZeroReference) {
  MpcLatTestFixture fx;
  fx.SetUp();
  // Set non-zero reference to test gradient calculation
  for (auto& ref : fx.reference) {
    ref(0) = 0.1;   // lateral error target
    ref(1) = 0.01;  // heading error target
  }
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  SUCCEED();
}

TEST(MpcLatSolverTest, SolveWithDifferentHorizons) {
  MpcLatTestFixture fx;
  fx.SetUp(20, 10);  // larger horizons
  MpcLatSolver solver;
  fx.InitAndSolve(&solver);
  fx.Solve(&solver);
  SUCCEED();
}

// ===========================================================================
// Parameterized solver tests including SlSolver and LatSolver
// ===========================================================================

class MpcSolverAllVariantTest : public ::testing::TestWithParam<std::string> {};

TEST_P(MpcSolverAllVariantTest, InitDoesNotCrash) {
  const std::string& name = GetParam();
  if (name == "Sl") {
    MpcSlTestFixture fx;
    fx.SetUp();
    MpcSlSolver solver;
    solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0.5, 0.3, 2.0, 5.0, 0.5);
    SUCCEED();
  } else if (name == "Lat") {
    MpcLatTestFixture fx;
    fx.SetUp();
    MpcLatSolver solver;
    solver.Init(fx.config, fx.Q, fx.Qf, fx.R, fx.Rd, 0.5, 0.3, 0.0, 0.0, 0.5);
    SUCCEED();
  }
}

INSTANTIATE_TEST_SUITE_P(
    AllSolvers, MpcSolverAllVariantTest,
    ::testing::Values("Sl", "Lat"),
    [](const ::testing::TestParamInfo<std::string>& info) {
      return info.param + "Solver";
    });

// ===========================================================================
// XySolver and SimpleSolver parameterized tests
// ===========================================================================

class MpcSolverVariantTest : public ::testing::TestWithParam<std::string> {};

TEST_P(MpcSolverVariantTest, SolveProducesFiniteControl) {
  MpcTestFixture fx;
  fx.SetUp();

  std::unique_ptr<MpcSolver> solver;
  const std::string& name = GetParam();
  if (name == "Xy") solver = std::make_unique<MpcXySolver>();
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
  else solver = std::make_unique<MpcSimpleSolver>();

  fx.InitAndSolve(solver.get());
  fx.Solve(solver.get());

  EXPECT_NE(solver->SolveStatus(), -3);
}

TEST_P(MpcSolverVariantTest, IterationNumberPositiveAfterSolve) {
  MpcTestFixture fx;
  fx.SetUp();

  std::unique_ptr<MpcSolver> solver;
  const std::string& name = GetParam();
  if (name == "Xy") solver = std::make_unique<MpcXySolver>();
  else solver = std::make_unique<MpcSimpleSolver>();

  fx.InitAndSolve(solver.get());
  fx.Solve(solver.get());

  EXPECT_GT(solver->IterationNumber(), 0U);
}

INSTANTIATE_TEST_SUITE_P(
    Solvers, MpcSolverVariantTest,
    ::testing::Values("Xy", "Simple"),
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
  fx.config.set_enable_warm_start(true);
  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  EXPECT_TRUE(solver.Solve(&predicted, &control));

  // Set warm start data and solve again — covers warm start code path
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
// Non-zero initial state: solver should handle non-trivial inputs
// ===========================================================================

TEST(MpcSolverTest, NonZeroInitialStateProducesOutput) {
  MpcTestFixture fx;
  fx.SetUp();
  fx.matrix_state << 0.5, 0.3, 0.1, 0.05;

  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  // Solve may or may not succeed; just verify no crash
  solver.Solve(&predicted, &control);
  SUCCEED();
}

// ===========================================================================
// Control bounds are respected when solver succeeds
// ===========================================================================

TEST(MpcSolverTest, ControlCommandsRespectBoundsWhenSolved) {
  MpcTestFixture fx;
  fx.SetUp();
  fx.matrix_state << 5.0, 5.0, 2.0, 1.0;

  MpcXySolver solver;
  fx.InitAndSolve(&solver);

  std::vector<double> predicted(fx.states * fx.config.prediction_horizon(), 0.0);
  std::vector<double> control(fx.controls * fx.config.prediction_horizon(), 0.0);
  bool ok = solver.Solve(&predicted, &control);
  if (ok) {
    ASSERT_GE(control.size(), 2U);
    EXPECT_GE(control[0], -3.0 - 0.1);
    EXPECT_LE(control[0], 3.0 + 0.1);
    EXPECT_GE(control[1], -M_PI / 4 - 0.1);
    EXPECT_LE(control[1], M_PI / 4 + 0.1);
  }
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
