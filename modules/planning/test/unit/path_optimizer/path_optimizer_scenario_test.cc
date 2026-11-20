#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

class PathOptimizerScenarioTest : public PathOptFixture {
 protected:
  void ExpectSolved(PathOptimizer* optimizer, const std::string& line,
                    const std::string& label) {
    auto info = scene_.Line(line);
    ASSERT_NE(info, nullptr);
    const PathBoundary* corridor = Find(line, label);
    ASSERT_NE(corridor, nullptr);
    ASSERT_TRUE(optimizer->Process(info, scene_.frame())) << label;
    EXPECT_EQ(info->path_data().label(), label);
    ExpectFeasible(info->path_data(), *corridor);
  }
};

TEST_F(PathOptimizerScenarioTest, LaneChangeBorrowAndShift_StayInside) {
  Prepare();
  auto optimizer = MakeOpt(false);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);

  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  auto* lane_change = scene_.status()->mutable_lane_change_status();
  lane_change->set_status(LaneChangeStatus::LANE_CHANGE);
  lane_change->set_turn_signal(pnc::TurnSignal::TURN_LEFT);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);

  Follow();
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.3);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);

  borrow->set_is_in_lane_borrow_scenario(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  shift->set_type(LateralShiftStatus::RIGHT);
  shift->set_distance_m(0.3);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  ExpectFeasible(info->path_data(), *regular);
}

TEST_F(PathOptimizerScenarioTest, PlatoonFollow_UsesSlackCorridor) {
  Prepare();
  auto optimizer = MakeOpt(false);
  Follow();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  ExpectSolved(optimizer.get(), "45", "regular");
}

TEST_F(PathOptimizerScenarioTest, PassThroughAndTollGate_StayInside) {
  Prepare();
  auto info = scene_.Line("45");
  const double target_s = EgoS() + 20.0;
  const auto ref = info->reference_line().GetReferencePoint(target_s);
  auto optimizer = MakeOpt(false);

  scene_.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  Follow();
  scene_.status()->mutable_emergency_pull_over_status()->set_plan_pull_over_path(
      true);
  auto* through = scene_.status()->mutable_path_point_to_pass_through();
  through->set_x(ref.x());
  through->set_y(ref.y());
  through->set_theta(ref.theta());
  ExpectSolved(optimizer.get(), "45", "regular");

  scene_.status()->clear_path_point_to_pass_through();
  scene_.status()->mutable_emergency_pull_over_status()->set_plan_pull_over_path(
      false);
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  pnc::PathPoint gate;
  gate.set_x(ref.x());
  gate.set_y(ref.y());
  gate.set_theta(ref.theta());
  gate.set_s(ref.s());
  for (auto& boundary : *info->mutable_path_boundary()) {
    if (boundary.label() == "regular") {
      boundary.set_toll_gate_occ_pass_through_point(gate);
      boundary.set_has_toll_gate_bilateral_constraint(true);
    }
  }
  ExpectSolved(optimizer.get(), "45", "regular");
}

TEST_F(PathOptimizerScenarioTest, VirtualLineSwitch_ArmsProtection) {
  Prepare();
  auto leader = Leader();
  ASSERT_NE(leader, nullptr) << LineIds(scene_.frame());
  BScene::MutableLine(leader)->set_id("9999");
  auto points = leader->reference_line().reference_points();
  ASSERT_GE(points.size(), 2u);
  for (auto& pt : points) {
    pt.set_x(pt.x() + 3.0);
    pt.set_y(pt.y() + 3.0);
  }
  BScene::MutableLine(leader)->set_path_points(points);

  auto optimizer = MakeOpt(false);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  Follow();
  leader->mutable_path_boundary()->clear();
  // Empty boundary still records the virtual-line init state, then fails.
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));

  const PathBoundary* regular = Regular("45");
  ASSERT_NE(regular, nullptr);
  ASSERT_TRUE(optimizer->Process(scene_.Line("45"), scene_.frame()));
  ExpectFeasible(scene_.Line("45")->path_data(), *regular);
  // Empty lane-change weights fall back to the default table when protection is on.
  auto config = opt_config_;
  config.mutable_path_optimizer_config()->clear_lane_change_weights();
  optimizer->Init(config);
  ASSERT_TRUE(optimizer->Process(scene_.Line("45"), scene_.frame()));

  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  leader->mutable_path_boundary()->clear();
  EXPECT_FALSE(optimizer->Process(leader, scene_.frame()));
}

TEST_F(PathOptimizerScenarioTest, BothCorridorsNarrow_MultiThreadFails) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  PathBoundary narrow = Uniform(*regular, -0.05, 0.05, "regular");
  PathBoundary fallback = Uniform(*regular, -0.05, 0.05, "fallback");
  Install(info.get(), narrow, &fallback);
  auto optimizer = MakeOpt(true);
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
}

class PathOptimizerTrailerTest : public PathOptFixture {
 protected:
  void SetUp() override {
    saved_ignore_trailer_ = FLAGS_path_plan_ignore_trailer;
    PathOptFixture::SetUp();
  }
  void TearDown() override {
    FLAGS_path_plan_ignore_trailer = saved_ignore_trailer_;
  }

  void JointTrailer() {
    auto* chassis = scene_.local_view()->chassis_info.get();
    auto* trailer = scene_.local_view()->trailer_detection.get();
    ASSERT_NE(chassis, nullptr);
    ASSERT_NE(trailer, nullptr);
    chassis->mutable_vehicle_body_info()->set_is_trailer_jointed(true);
    trailer->set_valid(true);
    trailer->set_theta(0.0);
    FLAGS_path_plan_ignore_trailer = false;
  }

  bool saved_ignore_trailer_ = true;
};

TEST_F(PathOptimizerTrailerTest, JointedTrailer_EmptyRoadStaysInside) {
  JointTrailer();
  Prepare();
  ASSERT_TRUE(pnc::TruckStateProvider::is_trailer_jointed());
  auto optimizer = MakeOpt(false);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "regular");
  ExpectFeasible(info->path_data(), *regular);
  // |kappa| above 0.05 takes the curved trailer-edge coefficient branch.
  SetKappa(info, 0.3);
  optimizer->Process(info, scene_.frame());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
