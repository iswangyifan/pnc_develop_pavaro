/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "unit/path_optimizer/path_optimizer_fixture.h"

#include "test/support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// !replan frame: shift-exit recovery, right-turn rate, and toll-gate weights.
TEST_F(PathOptFixture, StitchedFrame_RecoveryRightTurnAndToll) {
  PrepareAtSpeed(4.0);
  SeedPreviousTrajectory();
  scene_.status()->mutable_lane_break_decider_status()->set_status(
      LaneBreakDeciderStatus::FOLLOW);
  Build();
  Follow();
  Run();
  ASSERT_FALSE(scene_.frame()->is_replan());

  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  // Measured offset: the exit gap is |init l| once the shift turns off.
  SetEgoL(info, 0.15);
  for (auto& boundary : *info->mutable_path_boundary()) {
    boundary.set_is_path_boundary_clear(true);
  }
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  shift->set_emergency_shift(false);
  auto optimizer = MakeOpt(false);

  const double t0 = 5000.0;
  PlanningTestEnv::SetSimTime(t0);
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  optimizer->Process(info, scene_.frame());

  // Platoon lane-change while the stitch is still valid and the delay has ended.
  // A blocked corridor keeps the early pass-through boost from raising the rate.
  PlanningTestEnv::SetSimTime(t0 + 8.0);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  SetKappa(info, 0.0);
  SetEgoL(info, 0.0);
  for (auto& boundary : *info->mutable_path_boundary()) {
    boundary.set_obstacle_boundary(boundary.lane_boundary());
    boundary.set_is_path_boundary_clear(false);
  }
  const auto truck =
      pnc::TruckStateProvider::GetTruckState().tractor_state();
  auto* through = scene_.status()->mutable_path_point_to_pass_through();
  through->set_x(truck.x());
  through->set_y(truck.y());
  through->set_theta(truck.heading());
  optimizer->Process(info, scene_.frame());
  // Pass-through stays on the shifted line, so the lateral gap is the ego l.
  SetEgoL(info, 0.15);
  const auto on_line =
      info->reference_line().GetReferencePoint(regular->start_s());
  through->set_x(on_line.x());
  through->set_y(on_line.y());
  through->set_theta(on_line.theta());
  optimizer->Process(info, scene_.frame());
  auto tilted = BScene::MutableLine(info)->reference_points();
  for (auto& pt : tilted) {
    pt.set_theta(pt.theta() + 0.25);
  }
  BScene::MutableLine(info)->set_path_points(tilted);
  optimizer->Process(info, scene_.frame());
  SetEgoL(info, 0.4);
  const auto far =
      info->reference_line().GetReferencePoint(regular->start_s());
  through->set_x(far.x());
  through->set_y(far.y());
  through->set_theta(far.theta());
  optimizer->Process(info, scene_.frame());
  scene_.status()->clear_path_point_to_pass_through();
  for (auto& boundary : *info->mutable_path_boundary()) {
    boundary.set_is_path_boundary_clear(true);
  }
  Follow();
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);

  PlanningTestEnv::SetSimTime(t0 + 10.0);
  shift->set_type(LateralShiftStatus::NONE);
  optimizer->Process(info, scene_.frame());
  PlanningTestEnv::SetSimTime(t0 + 14.5);
  optimizer->Process(info, scene_.frame());
  PlanningTestEnv::SetSimTime(t0 + 9.0);
  optimizer->Process(info, scene_.frame());

  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  optimizer->Process(info, scene_.frame());
  SetEgoL(info, 0.05);
  shift->set_type(LateralShiftStatus::NONE);
  optimizer->Process(info, scene_.frame());

  // Gap at or above 0.2 m takes the wide-gap recovery exit.
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  PlanningTestEnv::SetSimTime(t0 + 20.0);
  optimizer->Process(info, scene_.frame());
  SetEgoL(info, 0.35);
  shift->set_type(LateralShiftStatus::NONE);
  PlanningTestEnv::SetSimTime(t0 + 25.0);
  optimizer->Process(info, scene_.frame());
  SetEgoL(info, 0.15);

  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  Follow();
  optimizer->Process(info, scene_.frame());
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  shift->set_type(LateralShiftStatus::NONE);
  optimizer->Process(info, scene_.frame());

  Follow();
  shift->set_emergency_shift(true);
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  optimizer->Process(info, scene_.frame());
  shift->set_emergency_shift(false);
  shift->set_type(LateralShiftStatus::NONE);

  const double ego_s = regular->start_s();
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, ego_s - 5.0,
           ego_s + 30.0);
  SetKappa(info, 0.02);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  optimizer->Process(info, scene_.frame());
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, ego_s - 25.0,
           ego_s - 8.0);
  optimizer->Process(info, scene_.frame());

  scene_.internal()->mutable_last_planning_status()
      ->mutable_scenario_status()
      ->set_scenario_type(pnc::ScenarioType::PLATOON_TOLL_GATE);
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  for (auto& boundary : *info->mutable_path_boundary()) {
    if (boundary.label() == "regular") {
      boundary.set_has_toll_gate_bilateral_constraint(true);
    }
  }
  optimizer->Process(info, scene_.frame());
  optimizer->Process(info, scene_.frame());

  // Platoon lane-change with a pass-through on the ego pose.
  PlanningTestEnv::SetSimTime(t0 + 40.0);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  const auto& pose = info->planning_start_point().path_point();
  through->set_x(pose.x());
  through->set_y(pose.y());
  through->set_theta(pose.theta());
  optimizer->Process(info, scene_.frame());

  // Time rollback while a shift-exit recovery is active, then a lane-follow
  // solve on another line so the replan reset sees a lane-id change.
  Follow();
  scene_.status()->clear_path_point_to_pass_through();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.15);
  PlanningTestEnv::SetSimTime(t0 + 50.0);
  optimizer->Process(info, scene_.frame());
  SetEgoL(info, 0.15);
  shift->set_type(LateralShiftStatus::NONE);
  PlanningTestEnv::SetSimTime(t0 + 55.0);
  optimizer->Process(info, scene_.frame());
  PlanningTestEnv::SetSimTime(t0 + 54.0);
  optimizer->Process(info, scene_.frame());
  auto leader = Leader();
  if (leader != nullptr) {
    leader->mutable_path_boundary()->clear();
    Follow();
    optimizer->Process(leader, scene_.frame());
  }
  SUCCEED();
}

// Tractor slack with l > 0, then a jointed trailer on a blocked corridor.
TEST_F(PathOptFixture, PositiveLSlack_AndTrailerBlockedCorridor) {
  auto* chassis = scene_.local_view()->chassis_info.get();
  auto* trailer = scene_.local_view()->trailer_detection.get();
  ASSERT_NE(chassis, nullptr);
  ASSERT_NE(trailer, nullptr);
  chassis->mutable_vehicle_body_info()->set_is_trailer_jointed(true);
  trailer->set_valid(true);
  trailer->set_theta(0.0);
  const bool saved_ignore = FLAGS_path_plan_ignore_trailer;
  const bool saved_kappa = FLAGS_enable_restrict_kappa_path_optimization;
  FLAGS_path_plan_ignore_trailer = true;
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  // Lane-change through a right turn skips the edge constraints past the curve.
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  scene_.status()->mutable_lane_change_status()->set_turn_signal(
      pnc::TurnSignal::TURN_RIGHT);
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, regular->start_s() - 10.0,
           regular->start_s() + 40.0);
  SetKappa(info, 0.03);
  auto optimizer = MakeOpt(false);
  optimizer->Process(info, scene_.frame());
  auto leader = Leader();
  if (leader != nullptr) {
    leader->mutable_path_boundary()->clear();
    optimizer->Process(leader, scene_.frame());
    scene_.status()->mutable_lane_change_status()->set_status(
        LaneChangeStatus::LANE_CHANGE_PREPARE);
    optimizer->Process(info, scene_.frame());
  }
  ShiftLaterally(info, -0.4);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  Follow();
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  shift->set_emergency_shift(false);
  for (auto side : {LateralShiftStatus::LEFT, LateralShiftStatus::RIGHT}) {
    shift->set_type(side);
    for (double distance : {0.1, 1.0}) {
      shift->set_distance_m(distance);
      optimizer->Process(info, scene_.frame());
    }
  }
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  shift->set_type(LateralShiftStatus::RIGHT);
  shift->set_distance_m(0.3);
  optimizer->Process(info, scene_.frame());

  FLAGS_enable_restrict_kappa_path_optimization = false;
  Follow();
  shift->set_type(LateralShiftStatus::NONE);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  optimizer->Process(info, scene_.frame());
  FLAGS_enable_restrict_kappa_path_optimization = saved_kappa;

  FLAGS_path_plan_ignore_trailer = false;
  const auto ahead = info->reference_line().GetReferencePoint(
      regular->start_s() + 15.0);
  auto* through = scene_.status()->mutable_path_point_to_pass_through();
  through->set_x(ahead.x());
  through->set_y(ahead.y());
  through->set_theta(ahead.theta());
  for (auto& boundary : *info->mutable_path_boundary()) {
    if (boundary.label() != "regular") {
      continue;
    }
    boundary.set_obstacle_boundary(boundary.lane_boundary());
    boundary.set_is_path_boundary_clear(false);
  }
  optimizer->Process(info, scene_.frame());

  PathBoundary invalid = Uniform(*regular, -2.0, 2.0, "regular");
  invalid.set_delta_s(0.0);
  info->mutable_path_boundary()->clear();
  info->mutable_path_boundary()->push_back(invalid);
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
  FLAGS_path_plan_ignore_trailer = saved_ignore;
}

// Slack-mode shift bounds, a blocked tractor corridor, and a right-turn widen.
TEST_F(PathOptFixture, SlackShiftAndBlockedTractorCorridor) {
  const bool saved_ignore = FLAGS_path_plan_ignore_trailer;
  FLAGS_path_plan_ignore_trailer = true;
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  SetKappa(info, 0.0);
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  shift->set_emergency_shift(false);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  Follow();
  auto optimizer = MakeOpt(false);

  SetEgoL(info, 0.4);
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.1);
  optimizer->Process(info, scene_.frame());
  shift->set_distance_m(1.0);
  optimizer->Process(info, scene_.frame());

  SetEgoL(info, -0.4);
  shift->set_type(LateralShiftStatus::RIGHT);
  shift->set_distance_m(0.1);
  optimizer->Process(info, scene_.frame());
  shift->set_distance_m(1.0);
  optimizer->Process(info, scene_.frame());

  // Hard bounds on a lane-change through a right turn.
  shift->set_type(LateralShiftStatus::NONE);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  MarkLane(info, pnc::LaneType::LAT_RIGHT_TURN_LANE, regular->start_s() - 10.0,
           regular->start_s() + 40.0);
  SetKappa(info, 0.03);
  optimizer->Process(info, scene_.frame());

  // Obstacle boundary matches the lane, so the tractor edge loop uses the
  // blocked-corridor side. A second pass skips edges past the right turn.
  for (auto& boundary : *info->mutable_path_boundary()) {
    boundary.set_obstacle_boundary(boundary.lane_boundary());
    boundary.set_is_path_boundary_clear(false);
  }
  Follow();
  SetKappa(info, 0.0);
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  optimizer->Process(info, scene_.frame());
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  SetKappa(info, 0.03);
  optimizer->Process(info, scene_.frame());

  FLAGS_path_plan_ignore_trailer = saved_ignore;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
