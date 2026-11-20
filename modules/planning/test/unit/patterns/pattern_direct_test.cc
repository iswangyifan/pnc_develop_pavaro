#include "patterns/autonomy/autonomy_pattern.h"
#include "patterns/platoon/platoon_pattern.h"

#include "common/planning_gflags/planning_gflags.h"
#include "common/trajectory/discretized_trajectory.h"
#include "patterns/pattern_fsm.h"
#include "platoon/platoon_instruction.h"
#include "support/d_scene.h"
#include "support/pat2_frame.h"

namespace deepway {
namespace planning {
namespace test {

// PatternManager swaps the pattern object before Process, so the arms that
// read PatternFsm inside the old object never run on the full planning path.
class PatternDirect : public Pat2Replay {
 protected:
  static PatternConfig Load(const std::string& path) {
    PatternConfig config;
    EXPECT_TRUE(Pattern::LoadConfig(path, &config));
    return config;
  }

  Pattern::Status RunPlatoon(PlatoonPattern* pattern) {
    DiscretizedTrajectory trajectory;
    return pattern->Process(snapshot_.frame(), &trajectory);
  }

  void Ready() {
    pnc::PlatoonState state = *view()->platoon_state;
    state.set_state(pnc::PlatoonState::READY);
    state.set_vehicle_pos(1);
    ASSERT_TRUE(PatternFsm::Instance()->Update(state, *view()->lead_vehicles));
    ASSERT_EQ(PatternFsm::Instance()->pattern_type(), PatternType::AUTONOMY);
  }
};

// Derived Init is not virtual, so PatternManager only runs Pattern::Init.
TEST_F(PatternDirect, DerivedInitRebuildsLaneFollow) {
  auto autonomy = std::make_unique<AutonomyPattern>(Load(FLAGS_pattern_autonomy_config_file),
                                                    internal_);
  EXPECT_TRUE(autonomy->Init(internal_));
  auto platoon = std::make_unique<PlatoonPattern>(Load(FLAGS_pattern_platoon_config_file),
                                                  internal_);
  EXPECT_TRUE(platoon->Init(internal_));
}

// Platoon scenario plus autonomy, pull-over plus autonomy, and toll plus
// autonomy each leave toward lane follow. Full planning would have swapped
// the pattern away before these checks.
TEST_F(PatternDirect, HeldPatternExitsToLaneFollow) {
  ASSERT_TRUE(BuildSnapshot());
  PlatoonPattern pattern(Load(FLAGS_pattern_platoon_config_file), internal_);
  ASSERT_TRUE(pattern.Init(internal_));
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::PLATOON);

  Ready();
  ASSERT_TRUE(BuildSnapshot());
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::LANE_FOLLOW);

  DScene::SetHnp(view(), pnc::HNPStatus::HNP_CONTROL);
  ASSERT_TRUE(PatternFsm::Instance()->Update(*view()->platoon_state, *view()->lead_vehicles));
  ASSERT_TRUE(BuildSnapshot());
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::PLATOON);

  DScene::SetHnp(view(), pnc::HNPStatus::HNP_MRM_1);
  ASSERT_TRUE(BuildSnapshot());
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::EMERGENCY_PULL_OVER);

  DScene::SetHnp(view(), pnc::HNPStatus::HNP_CONTROL);
  Ready();
  ASSERT_TRUE(BuildSnapshot());
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::LANE_FOLLOW);
}

TEST_F(PatternDirect, HeldTollPatternExitsToLaneFollowWhenAutonomy) {
  ASSERT_TRUE(BuildSnapshot());
  view()->platoon_state->set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  PlatoonInstruction::Instance()->Update(*view()->platoon_state, *view()->lead_vehicles,
                                         internal_);
  ASSERT_TRUE(BuildSnapshot());
  PlatoonPattern pattern(Load(FLAGS_pattern_platoon_config_file), internal_);
  ASSERT_TRUE(pattern.Init(internal_));
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::PLATOON_TOLL_GATE);

  view()->platoon_state->set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  PlatoonInstruction::Instance()->Update(*view()->platoon_state, *view()->lead_vehicles,
                                         internal_);
  Ready();
  ASSERT_TRUE(BuildSnapshot());
  ASSERT_NE(RunPlatoon(&pattern), Pattern::Status::UNKNOWN);
  EXPECT_EQ(ScenarioOf(internal_), pnc::ScenarioType::LANE_FOLLOW);
}

// A short line, a large lateral offset and a large heading offset each make
// the current reference line unusable.
TEST_F(PatternDirect, UnusableCurrentLineFailsClosed) {
  DScene::ClearVehicles(view());
  LeadVehicle::Instance()->reset();
  AutonomyPattern pattern(Load(FLAGS_pattern_autonomy_config_file), internal_);
  ASSERT_TRUE(pattern.Init(internal_));
  DiscretizedTrajectory trajectory;

  ReferenceLine short_line = LineAlong("ego-lane", pnc::Vec2d(0.0, 0.0), pnc::Vec2d(6.0, 0.0),
                                      4.0, 0.0, 1.0);
  ASSERT_TRUE(OpenFrame({short_line}));
  pattern.Process(frame_.get(), &trajectory);

  ReferenceLine side = LineAlong("ego-lane", pnc::Vec2d(-30.0, 10.0), pnc::Vec2d(80.0, 10.0),
                                 0.0, 0.0, 2.0);
  ASSERT_TRUE(OpenFrame({side}));
  pattern.Process(frame_.get(), &trajectory);

  ReferenceLine turned = LineAlong("ego-lane", pnc::Vec2d(-30.0, 0.0), pnc::Vec2d(80.0, 0.0),
                                   0.0, 0.0, 2.0);
  std::vector<pnc::PathPoint> points = turned.reference_points();
  for (auto& point : points) {
    point.set_theta(M_PI / 2.0);
  }
  turned.set_path_points(points);
  ASSERT_TRUE(OpenFrame({turned}));
  pattern.Process(frame_.get(), &trajectory);
}

// A one-point leader line and a social-only frame have no usable current or
// leader line. Toll distance and the leader-size check both take the empty path.
TEST_F(PatternDirect, EmptyLeaderGeometrySkipsToll) {
  ReferenceLine leader = LineAlong("lead-line", pnc::Vec2d(20.0, 0.0), pnc::Vec2d(22.0, 0.0),
                                   0.0, 0.0, 2.0);
  std::vector<pnc::PathPoint> one = leader.reference_points();
  one.resize(1);
  leader.set_path_points(one);
  leader.set_platooning_property(
      PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH, "virtual", leader.id(), 0.0,
      0.0);
  ASSERT_TRUE(OpenFrame({leader}));
  PlatoonPattern pattern(Load(FLAGS_pattern_platoon_config_file), internal_);
  ASSERT_TRUE(pattern.Init(internal_));
  DiscretizedTrajectory trajectory;
  pattern.Process(frame_.get(), &trajectory);

  ReferenceLine social = LineAlong("social-line", pnc::Vec2d(-20.0, 0.0), pnc::Vec2d(80.0, 0.0),
                                   0.0, 0.0, 2.0);
  social.set_platooning_property(
      PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH, "virtual", social.id(), 0.0,
      0.0);
  ASSERT_TRUE(OpenFrame({social}));
  pattern.Process(frame_.get(), &trajectory);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
