/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/path_optimizer/truck_model_optimizer.h"

#include <cmath>
#include <utility>
#include <vector>

#include "common/truck_config/truck_config_provider.h"
#include "support/private_access.h"
#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

PLANNING_TEST_BIND_PRIVATE(TruckBranchReferencePointsTag, TruckModelOptimizer,
                           reference_points_,
                           std::vector<pnc::PathPoint> TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchSmoothKappasTag, TruckModelOptimizer, smooth_kappas_,
    std::vector<double> TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckBranchReplanScaleTag, TruckModelOptimizer,
                           replan_delacy_scale_,
                           double TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckBranchIsReplanTag, TruckModelOptimizer,
                           is_replan_, bool TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckBranchIsReplanDelayTag, TruckModelOptimizer,
                           is_replan_delacy_, bool TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(TruckBranchInitSpeedTag, TruckModelOptimizer,
                           init_speed_, double TruckModelOptimizer::*);
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchSmoothKappaTag, TruckModelOptimizer, SmoothKappa,
    bool (TruckModelOptimizer::*)(const std::vector<pnc::PathPoint>&,
                                  std::vector<std::pair<double, double>>*));
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchFindSmoothKappaTag, TruckModelOptimizer, FindSmoothKappa,
    double (TruckModelOptimizer::*)(const double,
                                    const std::vector<std::pair<double, double>>&));
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchTractorCornerTag, TruckModelOptimizer, GetTractorCornerParams,
    void (TruckModelOptimizer::*)(const TruckModelOptimizer::CornerType&, double*,
                                  double*, double*));
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchTractorEdgeCoeffTag, TruckModelOptimizer,
    CalculateTractorEdgeLaterOffsetCoeff,
    TruckModelOptimizer::Partial (TruckModelOptimizer::*)(
        const size_t, const TruckModelOptimizer::CornerType&));
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchTrailerEdgeCoeffTag, TruckModelOptimizer,
    CalculateTrailerEdgeLaterOffsetCoeff,
    TruckModelOptimizer::Partial (TruckModelOptimizer::*)(
        const size_t, const TruckModelOptimizer::CornerType&));
PLANNING_TEST_BIND_PRIVATE(
    TruckBranchCalcStartConstraintTag, TruckModelOptimizer,
    CalculateStartPointConstraint,
    void (TruckModelOptimizer::*)(const pnc::PathPoint&));
PLANNING_TEST_BIND_PRIVATE(TruckBranchInitStateTag, TruckModelOptimizer,
                           init_state_, Eigen::VectorXd TruckModelOptimizer::*);

class TruckModelOptimizerBranchTest : public PathOptFixture {
 protected:
  void Arm(TruckModelOptimizer* optimizer) {
    optimizer->Init(opt_config_.path_optimizer_config().miscellaneous());
    optimizer->set_internal(scene_.internal_ptr());
    optimizer->set_weights(SampleWeights(opt_config_));
    optimizer->set_lane_change_status(scene_.status()->lane_change_status());
    auto info = scene_.Line("45");
    ASSERT_NE(info, nullptr);
    const double cruise = std::max(1.0, info->cruise_speed());
    const double speed = std::max(1.0, info->planning_start_point().v());
    optimizer->SetSpeedInfo(speed, cruise);
    optimizer->set_is_replan(scene_.frame()->is_replan(),
                             info->reference_line().id());
  }
};

TEST_F(TruckModelOptimizerBranchTest, NullAndSingleSampleBoundary) {
  Prepare();
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto& start = info->planning_start_point().path_point();
  EXPECT_FALSE(
      optimizer.OptimizePath(info->reference_line(), start, nullptr));

  // One sample means Length()==0, so Check() rejects start_s >= end_s.
  const PathBoundary single(20.0, 0.5, {{-2.0, 2.0}});
  EXPECT_FALSE(optimizer.OptimizePath(info->reference_line(), start, &single));
}

TEST_F(TruckModelOptimizerBranchTest, SmoothKappaAndFindSmoothKappaEdges) {
  TruckModelOptimizer optimizer;
  optimizer.Init(opt_config_.path_optimizer_config().miscellaneous());
  auto smooth_kappa = PrivateGet(TruckBranchSmoothKappaTag{});
  std::vector<std::pair<double, double>> table;
  EXPECT_FALSE((optimizer.*smooth_kappa)(
      std::vector<pnc::PathPoint>(), nullptr));

  std::vector<pnc::PathPoint> points(3);
  points[0].set_s(0.0);
  points[0].set_kappa(0.0);
  points[1].set_s(1.0);
  points[1].set_kappa(0.02);
  points[2].set_s(2.0);
  points[2].set_kappa(-0.01);
  ASSERT_TRUE((optimizer.*smooth_kappa)(points, &table));
  ASSERT_EQ(table.size(), 3u);

  auto find = PrivateGet(TruckBranchFindSmoothKappaTag{});
  EXPECT_DOUBLE_EQ((optimizer.*find)(-1.0, table), table.front().second);
  EXPECT_DOUBLE_EQ((optimizer.*find)(3.0, table), table.back().second);
  const double middle = (optimizer.*find)(0.5, table);
  EXPECT_TRUE(std::isfinite(middle));
  EXPECT_NEAR(middle, (table[0].second + table[1].second) / 2.0, 1e-9);
}

TEST_F(TruckModelOptimizerBranchTest, TractorCornerParams_AllTypes) {
  TruckModelOptimizer optimizer;
  optimizer.Init(opt_config_.path_optimizer_config().miscellaneous());
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  auto get = PrivateGet(TruckBranchTractorCornerTag{});

  double l = 0.0;
  double w = 0.0;
  double d = 0.0;
  (optimizer.*get)(TruckModelOptimizer::FRONT_CORNER, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, tractor.wheel_base() + tractor.front_overhang_length());
  EXPECT_DOUBLE_EQ(w, 0.0);
  EXPECT_DOUBLE_EQ(d, std::hypot(l, w));

  (optimizer.*get)(TruckModelOptimizer::FRONT_AXLE, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, tractor.wheel_base());
  EXPECT_DOUBLE_EQ(d, std::hypot(l, w));

  (optimizer.*get)(TruckModelOptimizer::REAR_AXLE, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, 0.0);
  EXPECT_DOUBLE_EQ(d, 0.0);

  (optimizer.*get)(TruckModelOptimizer::REAR_CORNER, &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, -tractor.back_overhang_length());
  EXPECT_DOUBLE_EQ(d, -std::hypot(l, w));

  l = 11.0;
  w = 22.0;
  d = 33.0;
  (optimizer.*get)(static_cast<TruckModelOptimizer::CornerType>(0), &l, &w, &d);
  EXPECT_DOUBLE_EQ(l, 11.0);
  EXPECT_DOUBLE_EQ(w, 22.0);
  EXPECT_DOUBLE_EQ(d, 33.0);
}

TEST_F(TruckModelOptimizerBranchTest, CurvedEdgeCoeffs_NeedInjectedKappa) {
  TruckModelOptimizer optimizer;
  optimizer.Init(opt_config_.path_optimizer_config().miscellaneous());
  auto& points = optimizer.*PrivateGet(TruckBranchReferencePointsTag{});
  points.clear();
  pnc::PathPoint point;
  point.set_s(5.0);
  points.push_back(point);
  auto& kappas = optimizer.*PrivateGet(TruckBranchSmoothKappasTag{});
  kappas = {0.0, 0.3, -0.3};

  auto tractor = PrivateGet(TruckBranchTractorEdgeCoeffTag{});
  auto trailer = PrivateGet(TruckBranchTrailerEdgeCoeffTag{});
  for (const size_t index : {1u, 2u}) {
    const TruckModelOptimizer::Partial tc =
        (optimizer.*tractor)(index, TruckModelOptimizer::FRONT_AXLE);
    const TruckModelOptimizer::Partial tv =
        (optimizer.*trailer)(index, TruckModelOptimizer::REAR_AXLE);
    EXPECT_TRUE(std::isfinite(tc.l));
    EXPECT_TRUE(std::isfinite(tc.theta));
    EXPECT_TRUE(std::isfinite(tc.constant));
    EXPECT_TRUE(std::isfinite(tv.l));
    EXPECT_TRUE(std::isfinite(tv.theta));
    EXPECT_DOUBLE_EQ(tv.beta, tv.theta);
  }
  // The sign branches differ between positive and negative curvature.
  EXPECT_LT((optimizer.*tractor)(1, TruckModelOptimizer::FRONT_AXLE).constant,
            0.0);
  EXPECT_GT((optimizer.*tractor)(2, TruckModelOptimizer::FRONT_AXLE).constant,
            0.0);
}

TEST_F(TruckModelOptimizerBranchTest, RapidConvergenceReplanScaleFloor) {
  Build();
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  TargetLaneConvergenceDecider::Result result;
  result.mode = TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE;
  result.replan_scale_floor = 1.0;
  result.l_convergence_rate = 3.0;
  optimizer.set_target_lane_convergence_result(result);
  optimizer.set_is_replan(false, "45");
  EXPECT_DOUBLE_EQ((optimizer.*PrivateGet(TruckBranchReplanScaleTag{})), 1.0);
}

TEST_F(TruckModelOptimizerBranchTest, ProtectionsCapLRate) {
  Prepare();
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  optimizer.set_reference_line_switch_protection_active(true);
  optimizer.set_lane_cruise_to_lead_follow_switch_protection_active(true);
  TargetLaneConvergenceDecider::Result rapid;
  rapid.mode = TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE;
  rapid.l_convergence_rate = 3.0;
  optimizer.set_target_lane_convergence_result(rapid);
  ASSERT_TRUE(optimizer.OptimizePath(
      info->reference_line(), info->planning_start_point().path_point(),
      regular));
  EXPECT_TRUE(optimizer.status());
}

TEST_F(TruckModelOptimizerBranchTest, EmergencyShiftGapBands) {
  Prepare();
  auto info = scene_.Line("45");
  ASSERT_NE(Regular(), nullptr);
  auto optimizer = MakeOpt(false);
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_emergency_shift(true);

  SetEgoL(info, 0.15);
  shift->set_distance_m(0.15);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  shift->set_distance_m(0.0);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  SetEgoL(info, 0.0);
  shift->set_distance_m(0.5);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
}

TEST_F(TruckModelOptimizerBranchTest, PlatoonLaneChangeNoPassThrough_Rate1000) {
  PrepareAtSpeed(4.0);
  // A matching previous trajectory clears is_replan so the early-return does
  // not skip the PLATOON + LANE_CHANGE boost.
  SeedPreviousTrajectory();
  Build();
  Follow();
  ASSERT_TRUE(Run("45"));
  ASSERT_FALSE(scene_.frame()->is_replan());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_NE(Regular(), nullptr);
  SnapToTruck(info);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  ASSERT_EQ(scene_.status()->path_point_to_pass_through().x(), 0.0);
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  // Run past the replan-delay window so is_replan_delacy_ is false.
  PlanningTestEnv::SetSimTime(2000.0);
  TruckModelOptimizer optimizer;
  Arm(&optimizer);
  PlanningTestEnv::SetSimTime(2010.0);
  // Empty lane id avoids the lane-change reset that would restart the delay.
  optimizer.set_is_replan(false, "");
  ASSERT_FALSE(optimizer.*PrivateGet(TruckBranchIsReplanTag{}));
  ASSERT_FALSE(optimizer.*PrivateGet(TruckBranchIsReplanDelayTag{}));
  ASSERT_TRUE(optimizer.OptimizePath(
      info->reference_line(), info->planning_start_point().path_point(),
      regular));
}

TEST_F(TruckModelOptimizerBranchTest, LargeCurveReplanResetsStartError) {
  TruckModelOptimizer optimizer;
  optimizer.Init(opt_config_.path_optimizer_config().miscellaneous());
  auto& points = optimizer.*PrivateGet(TruckBranchReferencePointsTag{});
  points.clear();
  for (int i = 0; i < 5; ++i) {
    pnc::PathPoint point;
    point.set_x(0.0);
    point.set_y(0.0);
    point.set_theta(0.0);
    point.set_s(static_cast<double>(i));
    point.set_kappa(0.05);
    points.push_back(point);
  }
  optimizer.*PrivateGet(TruckBranchIsReplanTag{}) = true;
  optimizer.*PrivateGet(TruckBranchInitSpeedTag{}) = 3.0;

  pnc::PathPoint start;
  start.set_x(0.0);
  start.set_y(0.5);
  start.set_theta(0.1);
  start.set_kappa(0.05);
  (optimizer.*PrivateGet(TruckBranchCalcStartConstraintTag{}))(start);

  const Eigen::VectorXd& state =
      optimizer.*PrivateGet(TruckBranchInitStateTag{});
  ASSERT_EQ(state.size(), 3);
  EXPECT_NEAR(state(0), 0.5, 1e-9);
  EXPECT_NEAR(state(1), 0.0, 1e-9);
  EXPECT_NEAR(state(2), 0.0, 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway