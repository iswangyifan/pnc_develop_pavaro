/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "unit/path_optimizer/path_optimizer_fixture.h"

#include "common/truck_state/truck_state_provider.h"
#include "test/support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Low speed, right-turn lane type, lead-vehicle curvature, shift and toll gate.
TEST_F(PathOptFixture, LowSpeedSpecialCases_StaySolvable) {
  PrepareAtSpeed(3.0);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const double start_s = regular->start_s();
  auto optimizer = MakeOpt(false);

  FLAGS_enable_gradually_discretization = true;
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, start_s - 20.0,
           start_s + 40.0);
  SetKappa(info, 0.03);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  scene_.status()->mutable_lane_change_status()->set_turn_signal(
      pnc::TurnSignal::TURN_RIGHT);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);

  // A right turn still ahead of the ego uses the front-of-ADC branch.
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, start_s + 30.0,
           start_s + 80.0);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  // Lead-vehicle curvature skips hard l bounds while following.
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  Follow();
  SetKappa(info, 0.02);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);

  // Slack mode: both signs of the shift target versus the init l.
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  shift->set_emergency_shift(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  for (auto side : {LateralShiftStatus::LEFT, LateralShiftStatus::RIGHT}) {
    shift->set_type(side);
    for (double distance : {0.05, 1.0}) {
      shift->set_distance_m(distance);
      optimizer->Process(info, scene_.frame());
    }
  }

  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.3);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  shift->set_type(LateralShiftStatus::RIGHT);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  shift->set_emergency_shift(true);
  for (double gap : {0.05, 0.2, 0.5}) {
    shift->set_distance_m(gap);
    ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  }
  shift->set_emergency_shift(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  shift->set_type(LateralShiftStatus::NONE);

  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  for (auto& boundary : *info->mutable_path_boundary()) {
    if (boundary.label() == "regular") {
      boundary.set_has_toll_gate_bilateral_constraint(true);
    }
  }
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);
  FLAGS_enable_gradually_discretization = false;
}

// Five raw turn-around frames arm the hold, then speed, falling edge and timeout.
TEST_F(PathOptFixture, TurnAround_StateMachineRuns) {
  PrepareAtSpeed(4.0);
  auto info = scene_.Line("45");
  ASSERT_NE(Regular(), nullptr);
  const double start_s = Regular()->start_s();
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  Follow();
  MarkLane(info, pnc::LaneType::LAT_U_TURN_LANE, start_s - 30.0,
           start_s + 80.0);
  SetKappa(info, 0.08);
  SetEgoL(info, 0.4);
  auto optimizer = MakeOpt(false);
  PlanningTestEnv::SetSimTime(1000.0);
  for (int i = 0; i < 5; ++i) {
    PlanningTestEnv::SetSimTime(1000.0 + 0.2 * i);
    optimizer->Process(info, scene_.frame());
  }
  // Leave the u-turn scenario so the raw flag falls. Same frame, same speed.
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  SetKappa(info, 0.02);
  PlanningTestEnv::SetSimTime(1002.0);
  optimizer->Process(info, scene_.frame());
  PlanningTestEnv::SetSimTime(1002.4);
  optimizer->Process(info, scene_.frame());
  PlanningTestEnv::SetSimTime(1020.0);
  optimizer->Process(info, scene_.frame());

  // The other two id clauses, then a scenario that matches none of them.
  BScene::MutableLine(info)->set_id("9999");
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  SetKappa(info, 0.08);
  optimizer->Process(info, scene_.frame());
  BScene::MutableLine(info)->set_id("9998");
  scene_.SetScenario(pnc::ScenarioType::VEHICLE_FOLLOW,
                     pnc::StageType::VEHICLE_FOLLOW_STAGE);
  SetEgoL(info, -0.4);
  optimizer->Process(info, scene_.frame());
  BScene::MutableLine(info)->set_id("45");
  scene_.SetScenario(pnc::ScenarioType::EMERGENCY_STOP,
                     pnc::StageType::EMERGENCY_STOP_RECENTER);
  optimizer->Process(info, scene_.frame());
  SUCCEED();
}

// A matching previous trajectory should clear is_replan for one more solve.
TEST_F(PathOptFixture, StitchedFrame_SolvesWithoutReplan) {
  PrepareAtSpeed(4.0);
  SeedPreviousTrajectory();
  scene_.status()->mutable_lane_break_decider_status()->set_status(
      LaneBreakDeciderStatus::FOLLOW);
  Build();
  Follow();
  Run();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  auto optimizer = MakeOpt(false);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);
  EXPECT_FALSE(scene_.frame()->is_replan());

  // Expire the replan-delay hold with the truck sitting on the reference line.
  PlanningTestEnv::SetSimTime(pnc::Time::NowInSeconds() + 30.0);
  SnapToTruck(info);
  Follow();
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));

  auto* shift = scene_.status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_emergency_shift(false);
  shift->set_distance_m(0.15);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  shift->set_distance_m(0.6);
  optimizer->Process(info, scene_.frame());

  const auto& start = info->planning_start_point().path_point();
  auto* through = scene_.status()->mutable_path_point_to_pass_through();
  through->set_x(start.x());
  through->set_y(start.y());
  through->set_theta(start.theta());
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  optimizer->Process(info, scene_.frame());

  const double ego_s = regular->start_s();
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, ego_s + 25.0,
           ego_s + 70.0);
  Follow();
  optimizer->Process(info, scene_.frame());
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, ego_s - 40.0,
           ego_s - 8.0);
  optimizer->Process(info, scene_.frame());
}

// Identical geometry with a kappa jump arms the similar-line hold, then exits.
TEST_F(PathOptFixture, SimilarVirtualLine_HoldThenExpires) {
  Prepare();
  auto leader = Leader();
  auto ego = scene_.Line("45");
  ASSERT_NE(leader, nullptr);
  auto points = ego->reference_line().reference_points();
  ASSERT_GE(points.size(), 2u);
  for (auto& pt : points) {
    pt.set_x(pt.x() - std::sin(pt.theta()) * 0.5);
    pt.set_y(pt.y() + std::cos(pt.theta()) * 0.5);
  }
  BScene::MutableLine(leader)->set_id("9999");
  BScene::MutableLine(leader)->set_path_points(points);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  Follow();
  auto optimizer = MakeOpt(false);
  leader->mutable_path_boundary()->clear();
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  ASSERT_TRUE(optimizer->Process(ego, scene_.frame()));
  PlanningTestEnv::SetSimTime(pnc::Time::NowInSeconds() + 0.2);
  ASSERT_TRUE(optimizer->Process(ego, scene_.frame()));
  PlanningTestEnv::SetSimTime(pnc::Time::NowInSeconds() + 10.0);
  optimizer->Process(ego, scene_.frame());

  // Re-arm, then leave via a lane-status change and a time rollback.
  leader->mutable_path_boundary()->clear();
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  ASSERT_TRUE(optimizer->Process(ego, scene_.frame()));
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  optimizer->Process(ego, scene_.frame());

  Follow();
  leader->mutable_path_boundary()->clear();
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  ASSERT_TRUE(optimizer->Process(ego, scene_.frame()));
  PlanningTestEnv::SetSimTime(pnc::Time::NowInSeconds() - 50.0);
  optimizer->Process(ego, scene_.frame());

  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  leader->mutable_path_boundary()->clear();
  optimizer->Process(leader, scene_.frame());

  // A one-point line and a very short line take the early similarity exits.
  auto one = ego->reference_line().reference_points();
  one.resize(1);
  BScene::MutableLine(leader)->set_path_points(one);
  leader->mutable_path_boundary()->clear();
  Follow();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  optimizer->Process(ego, scene_.frame());

  auto short_line = ego->reference_line().reference_points();
  if (short_line.size() > 2) {
    short_line.resize(2);
    short_line[1].set_x(short_line[0].x() + 0.5);
    short_line[1].set_y(short_line[0].y());
  }
  BScene::MutableLine(leader)->set_path_points(short_line);
  leader->mutable_path_boundary()->clear();
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  optimizer->Process(ego, scene_.frame());

  // A short current line fails the similarity length check. A small lateral
  // offset with a heading change takes the theta-jump arm.
  pnc::SLPoint ego_sl;
  const auto tractor =
      pnc::TruckStateProvider::GetTruckState().tractor_state();
  ego->reference_line().XYToSL(pnc::Vec2d(tractor.x(), tractor.y()), &ego_sl);
  auto trimmed = ego->reference_line().reference_points();
  std::vector<pnc::PathPoint> near;
  for (const auto& pt : trimmed) {
    if (pt.s() >= ego_sl.s() - 1.0 && pt.s() <= ego_sl.s() + 4.0) {
      near.push_back(pt);
    }
  }
  if (near.size() >= 2) {
    BScene::MutableLine(ego)->set_path_points(near);
  }
  auto headed = leader->reference_line().reference_points();
  for (auto& pt : headed) {
    pt.set_x(pt.x() - std::sin(pt.theta()) * 0.1);
    pt.set_y(pt.y() + std::cos(pt.theta()) * 0.1);
    pt.set_theta(pt.theta() + 0.2);
  }
  BScene::MutableLine(leader)->set_path_points(headed);
  leader->mutable_path_boundary()->clear();
  Follow();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
  optimizer->Process(ego, scene_.frame());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
