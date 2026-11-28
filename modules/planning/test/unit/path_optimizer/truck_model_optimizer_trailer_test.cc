/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/path_optimizer/truck_model_optimizer.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "unit/path_optimizer/path_optimizer_trailer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

PLANNING_TEST_BIND_PRIVATE(TruckInitStateTag, TruckModelOptimizer, init_state_,
                           Eigen::VectorXd TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(
    TruckReferencePointsTag, TruckModelOptimizer, reference_points_,
    std::vector<pnc::PathPoint> TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckSmoothKappasTag, TruckModelOptimizer,
                           smooth_kappas_,
                           std::vector<double> TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckNumKnotsTag, TruckModelOptimizer, num_of_knots_,
                           int TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckHasPassThroughTag, TruckModelOptimizer,
                           has_pass_through_target_,
                           bool TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckPassTargetXTag, TruckModelOptimizer,
                           pass_through_target_x_,
                           double TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckPassTargetYTag, TruckModelOptimizer,
                           pass_through_target_y_,
                           double TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckPassTargetIndexTag, TruckModelOptimizer,
                           pass_through_target_index_,
                           int TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(
    TruckCalcStartConstraintTag, TruckModelOptimizer,
    CalculateStartPointConstraint,
    void (TruckModelOptimizer::*)(const pnc::PathPoint&));
PLANNING_TEST_BIND_PRIVATE(
    TruckGetTrailerCornerParamsTag, TruckModelOptimizer, GetTrailerCornerParams,
    void (TruckModelOptimizer::*)(const TruckModelOptimizer::CornerType&, double*,
                                  double*, double*));
PLANNING_TEST_BIND_PRIVATE(
    TruckTrailerStationTag, TruckModelOptimizer,
    CalculateTrailerStationByInIndex,
    double (TruckModelOptimizer::*)(const size_t, const double));
PLANNING_TEST_BIND_PRIVATE(
    TruckTrailerEdgeCoeffTag, TruckModelOptimizer,
    CalculateTrailerEdgeLaterOffsetCoeff,
    TruckModelOptimizer::Partial (TruckModelOptimizer::*)(
        const size_t, const TruckModelOptimizer::CornerType&));
PLANNING_TEST_BIND_PRIVATE(
    TruckCalcTargetInfoTag, TruckModelOptimizer, CalculateTargetInfo,
    void (TruckModelOptimizer::*)(const ReferenceLine&));

class TruckModelOptimizerTrailerTest : public PathOptTrailerFixture {
 protected:
  void Arm(TruckModelOptimizer* optimizer) {
    optimizer->Init(opt_config_.path_optimizer_config().miscellaneous());
    optimizer->set_internal(scene_.internal_ptr());
    optimizer->set_weights(SampleWeights(opt_config_));
    optimizer->set_lane_change_status(scene_.status()->lane_change_status());
  }
};

// Four states (l, tractor theta error, trailer theta error, kappa) are built
// only when the trailer gate is open.
TEST_F(TruckModelOptimizerTrailerTest, TrailerStartStateIs4D) {
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  auto& points = optimizer.*PrivateGet(TruckReferencePointsTag{});
  points.clear();
  pnc::PathPoint reference;
  reference.set_x(100.0);
  reference.set_y(0.0);
  reference.set_theta(0.0);
  reference.set_s(0.0);
  points.push_back(reference);

  pnc::PathPoint start;
  start.set_x(100.0);
  start.set_y(1.5);
  start.set_theta(0.1);
  start.set_theta_sub(0.25);
  start.set_kappa(0.0);
  (optimizer.*PrivateGet(TruckCalcStartConstraintTag{}))(start);

  const Eigen::VectorXd& state = optimizer.*PrivateGet(TruckInitStateTag{});
  ASSERT_EQ(state.size(), 4);
  EXPECT_NEAR(state(0), 1.5, 1e-9);
  EXPECT_NEAR(state(1), 0.1, 1e-9);
  EXPECT_NEAR(state(2), 0.15, 1e-9);
  EXPECT_NEAR(state(3), 0.0, 1e-9);

  // HMI "not towing" overrides the chassis bit and returns the 3-state path.
  pnc::TruckStateProvider::SetHmiTowing(2);
  RefreshTruckState();
  ASSERT_FALSE(pnc::TruckStateProvider::is_trailer_jointed());
  (optimizer.*PrivateGet(TruckCalcStartConstraintTag{}))(start);
  EXPECT_EQ((optimizer.*PrivateGet(TruckInitStateTag{})).size(), 3);
  pnc::TruckStateProvider::SetHmiTowing(1);
}

TEST_F(TruckModelOptimizerTrailerTest, TrailerCornerParams_AllTypes) {
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  const auto& trailer = pnc::TruckConfigProvider::GetConfig().trailer_config();
  auto get = PrivateGet(TruckGetTrailerCornerParamsTag{});

  double l = 0.0;
  double w = 0.0;
  double d = 0.0;
  (optimizer.*get)(TruckModelOptimizer::FRONT_CORNER, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, trailer.front_overhang_length());
  EXPECT_DOUBLE_EQ(w, 0.0);
  EXPECT_DOUBLE_EQ(d, std::hypot(l, w));

  (optimizer.*get)(TruckModelOptimizer::FRONT_AXLE, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, 0.0);
  EXPECT_DOUBLE_EQ(w, 0.0);
  EXPECT_DOUBLE_EQ(d, 0.0);

  (optimizer.*get)(TruckModelOptimizer::REAR_AXLE, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, -trailer.wheel_base());
  EXPECT_DOUBLE_EQ(w, 0.0);
  EXPECT_DOUBLE_EQ(d, -std::hypot(l, w));

  (optimizer.*get)(TruckModelOptimizer::REAR_CORNER, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, -trailer.wheel_base() - trailer.back_overhang_length());
  EXPECT_DOUBLE_EQ(w, 0.0);
  EXPECT_DOUBLE_EQ(d, -std::hypot(l, w));

  // Unknown enum value falls through the switch without touching the outputs.
  l = 11.0;
  w = 22.0;
  d = 33.0;
  (optimizer.*get)(static_cast<TruckModelOptimizer::CornerType>(0), &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, 11.0);
  EXPECT_DOUBLE_EQ(w, 22.0);
  EXPECT_DOUBLE_EQ(d, 33.0);
}

TEST_F(TruckModelOptimizerTrailerTest, TrailerStationAndEdgeCoeff) {
  TruckModelOptimizer optimizer;
  Arm(&optimizer);

  auto& points = optimizer.*PrivateGet(TruckReferencePointsTag{});
  points.clear();
  pnc::PathPoint point;
  point.set_s(10.0);
  points.push_back(point);
  auto& kappas = optimizer.*PrivateGet(TruckSmoothKappasTag{});
  kappas = {0.0, 0.3, -0.3};

  auto station = PrivateGet(TruckTrailerStationTag{});
  EXPECT_DOUBLE_EQ((optimizer.*station)(0, 5.0), 15.0);

  auto coeff = PrivateGet(TruckTrailerEdgeCoeffTag{});
  const auto& trailer = pnc::TruckConfigProvider::GetConfig().trailer_config();
  const TruckModelOptimizer::Partial straight =
      (optimizer.*coeff)(0, TruckModelOptimizer::REAR_AXLE);
  EXPECT_DOUBLE_EQ(straight.l, 1.0);
  EXPECT_DOUBLE_EQ(straight.theta, -trailer.wheel_base());
  EXPECT_DOUBLE_EQ(straight.beta, -trailer.wheel_base());
  EXPECT_DOUBLE_EQ(straight.constant, 0.0);

  // SmoothKappa clamps to +/-0.03 in production, so the curved branches are
  // only reachable by injecting smooth_kappas_ directly.
  const TruckModelOptimizer::Partial left =
      (optimizer.*coeff)(1, TruckModelOptimizer::REAR_AXLE);
  const TruckModelOptimizer::Partial right =
      (optimizer.*coeff)(2, TruckModelOptimizer::REAR_AXLE);
  EXPECT_GT(left.l, 0.0);
  EXPECT_GT(right.l, 0.0);
  EXPECT_DOUBLE_EQ(left.beta, left.theta);
  EXPECT_DOUBLE_EQ(right.beta, right.theta);
  EXPECT_LT(left.constant, 0.0);
  EXPECT_GT(right.constant, 0.0);
  EXPECT_TRUE(std::isfinite(left.theta));
  EXPECT_TRUE(std::isfinite(right.theta));
}

// The trailer adds an extra 4 m pull-over buffer before the pass-through
// target, so the target index moves earlier than the tractor-only case.
TEST_F(TruckModelOptimizerTrailerTest, TrailerPassThroughTarget_OffsetsEarlier) {
  Build();
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const ReferenceLine& line = info->reference_line();
  ASSERT_GE(line.reference_points().size(), 2u);

  auto& points = optimizer.*PrivateGet(TruckReferencePointsTag{});
  points.assign(line.reference_points().begin(),
                line.reference_points().end());
  optimizer.*PrivateGet(TruckNumKnotsTag{}) =
      static_cast<int>(points.size());

  const auto target =
      line.GetReferencePoint(EgoS() + 20.0);
  optimizer.*PrivateGet(TruckHasPassThroughTag{}) = true;
  optimizer.*PrivateGet(TruckPassTargetXTag{}) = target.x();
  optimizer.*PrivateGet(TruckPassTargetYTag{}) = target.y();
  scene_.status()
      ->mutable_emergency_pull_over_status()
      ->set_plan_pull_over_path(true);

  auto calculate = PrivateGet(TruckCalcTargetInfoTag{});
  (optimizer.*calculate)(line);
  const int with_trailer =
      optimizer.*PrivateGet(TruckPassTargetIndexTag{});

  pnc::TruckStateProvider::SetHmiTowing(2);
  RefreshTruckState();
  ASSERT_FALSE(pnc::TruckStateProvider::is_trailer_jointed());
  (optimizer.*calculate)(line);
  const int tractor_only =
      optimizer.*PrivateGet(TruckPassTargetIndexTag{});
  pnc::TruckStateProvider::SetHmiTowing(1);

  EXPECT_LT(with_trailer, tractor_only);
}

// Both lateral signs exercise the L1286-1298 box-constraint split.
TEST_F(TruckModelOptimizerTrailerTest, TrailerBothLSides_Solve) {
  Prepare();
  AssertTrailerGateOpen();
  auto optimizer = MakeOpt(false);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);

  SetEgoL(info, 0.4);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);

  SetEgoL(info, -0.4);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway