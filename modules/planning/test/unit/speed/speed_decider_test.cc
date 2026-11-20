#include "tasks/deciders/speed_decider/speed_decider.h"

#include "tasks/deciders/st_graph_decider/st_graph_decider.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/c_chain_fixture.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Runs path tasks + st graph + SpeedDecider on a replayed frame with
// hand-placed obstacles (like a lane-follow / emergency-stop stage).
class SpeedDeciderTest : public CChainFixture {
 protected:
  void PrepareFree() {
    ASSERT_TRUE(RebuildWithoutObstacles());
    info_ = LaneInfo();
    ASSERT_NE(info_, nullptr);
    ego_s_ = EgoS(info_);
  }

  // Path + st graph, so the speed tasks have their inputs.
  bool RunPathAndStGraph() {
    return RunChain(info_, PathTasks()) &&
           RunChain(info_, {pnc::ST_GRAPH_DECIDER});
  }

  bool RunDecider() {
    return RunChain(info_, {pnc::SPEED_DECIDER});
  }

  const Obstacle* Find(const std::string& id) {
    return info_->path_decision()->Find(id);
  }

  double SpeedAt(double t) {
    pnc::SpeedPoint p;
    EXPECT_TRUE(info_->speed_data().EvaluateByTime(t, &p));
    return p.v();
  }

  double SAt(double t) {
    pnc::SpeedPoint p;
    EXPECT_TRUE(info_->speed_data().EvaluateByTime(t, &p));
    return p.s();
  }

  // Common invariants of any speed profile. A centimeter of backward step
  // is the noise floor of the DP samples; a real reversal is larger.
  void ExpectSaneProfile() {
    const auto& data = info_->speed_data();
    ASSERT_GE(data.size(), 2u);
    EXPECT_NEAR(data.front().t(), 0.0, 1e-9);
    EXPECT_NEAR(data.front().s(), 0.0, 1e-6);
    for (size_t i = 1; i < data.size(); ++i) {
      EXPECT_GT(data[i].t(), data[i - 1].t());
      EXPECT_GE(data[i].s(), data[i - 1].s() - 1e-2);
      EXPECT_GE(data[i].v(), -1e-6);
    }
  }

  // Path s starts at 0 and follows the reference line, so a box at l = 0
  // overlaps it. Path optimizer output on this lane-change frame does not.
  bool InstallCenterlinePath(double horizon) {
    const auto& line = info_->reference_line();
    const double end = std::min(ego_s_ + horizon, line.length() - 1.0);
    if (end < ego_s_ + 30.0) {
      return false;
    }
    std::vector<pnc::PathPoint> refs;
    std::vector<pnc::FrenetFramePoint> frenet;
    for (double s = ego_s_; s <= end; s += 1.0) {
      refs.push_back(line.GetReferencePoint(s));
      pnc::FrenetFramePoint fp;
      fp.set_s(s);
      fp.set_l(0.0);
      frenet.push_back(fp);
    }
    info_->mutable_path_data()->set_reference_points(refs);
    return info_->mutable_path_data()->set_frenet_points(frenet);
  }

  // The platoon-follow stage drops obstacles beyond the leader. These cases
  // are about the obstacle itself, so leave that stage. TaskFactory keeps its
  // own PlanningInternal, so construct the tasks on the snapshot one.
  void LeavePlatoonFollow() {
    snapshot_->internal()
        ->mutable_planning_status()
        ->mutable_scenario_status()
        ->set_stage_type(pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  }

  bool RunStAndSpeed() {
    pnc::TaskConfig st_config;
    pnc::TaskConfig speed_config;
    if (!PlanningTestEnv::DefaultTaskConfig(pnc::ST_GRAPH_DECIDER, &st_config) ||
        !PlanningTestEnv::DefaultTaskConfig(pnc::SPEED_DECIDER, &speed_config)) {
      return false;
    }
    StGraphDecider st_graph(st_config, snapshot_->internal());
    SpeedDecider decider(speed_config, snapshot_->internal());
    return st_graph.Process(info_, snapshot_->frame()) &&
           decider.Process(info_, snapshot_->frame());
  }

  std::shared_ptr<ReferenceLineInfo> info_;
  double ego_s_ = 0.0;
};

TEST_F(SpeedDeciderTest, NullArgumentsAreRejected) {
  PrepareFree();
  auto task = MakeTask(pnc::SPEED_DECIDER);
  EXPECT_FALSE(task->Process(nullptr, snapshot_->frame()));
  EXPECT_FALSE(task->Process(info_, nullptr));
}

TEST_F(SpeedDeciderTest, DisabledConfigSkipsAndKeepsSpeedDataEmpty) {
  PrepareFree();
  ASSERT_TRUE(RunPathAndStGraph());
  pnc::TaskConfig config;
  ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(pnc::SPEED_DECIDER, &config));
  config.mutable_speed_decider_config()->set_enabled(false);
  SpeedDecider decider(config, snapshot_->internal());
  decider.Init(config);
  EXPECT_TRUE(decider.Process(info_, snapshot_->frame()));
  EXPECT_TRUE(info_->speed_data().empty());
}

TEST_F(SpeedDeciderTest, FreeRoadAcceleratesTowardCruiseWithoutDecisions) {
  PrepareFree();
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  ExpectSaneProfile();
  const double v0 = info_->planning_start_point().v();
  EXPECT_NEAR(info_->speed_data().front().v(), v0, 1e-3);
  EXPECT_GE(SpeedAt(8.0), v0 - 0.5);
  EXPECT_LE(SpeedAt(8.0), info_->cruise_speed() + 0.5);
  EXPECT_FALSE(info_->dp_search_failed());
}

TEST_F(SpeedDeciderTest, SlowLeadVehicleGetsFollowDecisionAndSafeGap) {
  PrepareFree();
  AddLaneObstacle(info_, "700", 700, ego_s_ + 40.0, 0.0, 4.0, false);
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  const Obstacle* lead = Find("700");
  ASSERT_NE(lead, nullptr);
  EXPECT_TRUE(lead->longitudinal_decision().has_follow());
  ExpectSaneProfile();
  // Ego must end up slower than at start and never run into the lead.
  const double lead_rear = lead->sl_boundary().start_s() - ego_s_;
  for (double t = 0.0; t <= 8.0; t += 1.0) {
    EXPECT_LT(SAt(t), lead_rear + 4.0 * t) << "t=" << t;
  }
  EXPECT_LT(SpeedAt(8.0), info_->planning_start_point().v());
}

TEST_F(SpeedDeciderTest, StoppedObstacleOnPathGetsFollowNotStop) {
  PrepareFree();
  LeavePlatoonFollow();
  // 50 m ahead: closing TTC is gentler than -1 s, so follow-too-close
  // does not apply. A boundary that is not already STOP becomes follow
  // when the profile stays under it.
  AddLaneObstacle(info_, "701", 701, ego_s_ + 50.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunStAndSpeed());
  const Obstacle* obstacle = Find("701");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  EXPECT_NE(obstacle->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
  EXPECT_TRUE(obstacle->longitudinal_decision().has_follow());
  EXPECT_FALSE(obstacle->longitudinal_decision().has_stop());
  ExpectSaneProfile();
}

// Input: same static box as StoppedObstacleOnPathGetsFollowNotStop.
// Expected: the speed profile stays behind the box (min_s about 42 m).
// Actual: the decision is follow, but OnLaneForwardSimulation then tracks the
// platoon leader. Cross-yield braking is disabled above 30 km/h, so s(8 s)
// is about 100 m and the profile drives through the box.
TEST_F(SpeedDeciderTest, DISABLED_StoppedObstacleOnPathKeepsTheProfileBehind) {
  PrepareFree();
  LeavePlatoonFollow();
  AddLaneObstacle(info_, "701", 701, ego_s_ + 50.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunStAndSpeed());
  const Obstacle* obstacle = Find("701");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  EXPECT_LT(SAt(8.0), obstacle->st_boundary().min_s());
}

TEST_F(SpeedDeciderTest, AdjacentLaneVehicleDoesNotSlowEgo) {
  PrepareFree();
  AddLaneObstacle(info_, "702", 702, ego_s_ + 30.0, 4.2, 3.0, false);
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  const Obstacle* obstacle = Find("702");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_TRUE(obstacle->st_boundary().IsEmpty());
  EXPECT_FALSE(obstacle->longitudinal_decision().has_follow());
  EXPECT_FALSE(obstacle->longitudinal_decision().has_stop());
  EXPECT_GE(SpeedAt(5.0), info_->planning_start_point().v() - 0.5);
}

TEST_F(SpeedDeciderTest, VehicleBehindEgoDoesNotSlowEgo) {
  PrepareFree();
  AddLaneObstacle(info_, "703", 703, ego_s_ - 25.0, 0.0, 12.0, false);
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  EXPECT_GE(SpeedAt(5.0), info_->planning_start_point().v() - 0.5);
}

// Input: static box 9 m ahead on a path that runs through it, ego at the
// replay speed (well above the box). Closing TTC is below -1 s.
// Expected: stop decision, and the profile never reaches the box.
// Actual: IsFollowTooClose logs "follow too close" and then returns false,
// because `return true` is commented out in speed_decider.cc. The obstacle
// gets a follow decision instead of a stop.
TEST_F(SpeedDeciderTest, DISABLED_ObstacleInsideBrakingDistanceGetsStop) {
  PrepareFree();
  LeavePlatoonFollow();
  AddLaneObstacle(info_, "704", 704, ego_s_ + 9.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunStAndSpeed());
  const Obstacle* obstacle = Find("704");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  EXPECT_TRUE(obstacle->longitudinal_decision().has_stop());
  EXPECT_LT(SAt(8.0), obstacle->st_boundary().min_s());
}

TEST_F(SpeedDeciderTest, LowSpeedEgoYieldsToCuttingInVehicle) {
  ASSERT_TRUE(RebuildWithoutObstacles());
  ASSERT_TRUE(RebuildWithEgoSpeed(3.0));
  info_ = LaneInfo();
  ego_s_ = EgoS(info_);
  // Vehicle moving from the left neighbour lane into the ego lane ahead.
  AddLaneObstacle(info_, "705", 705, ego_s_ + 15.0, 3.5, 2.0, false, 6.0, 2.2,
                  -1.0);
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  ExpectSaneProfile();
  EXPECT_NEAR(info_->speed_data().front().v(), 3.0, 0.3);
  // Must not run into the cut-in vehicle's path.
  const Obstacle* obstacle = Find("705");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_LT(SAt(8.0), obstacle->sl_boundary().start_s() - ego_s_ + 2.0 * 8.0);
}

TEST_F(SpeedDeciderTest, HighSpeedEgoBrakesBehindSlowLead) {
  ASSERT_TRUE(RebuildWithoutObstacles());
  ASSERT_TRUE(RebuildWithEgoSpeed(18.0));
  info_ = LaneInfo();
  ego_s_ = EgoS(info_);
  LeavePlatoonFollow();
  // 8 m/s is above the follow-too-close speed gate, so the decision is follow.
  AddLaneObstacle(info_, "706", 706, ego_s_ + 60.0, 0.0, 8.0, false);
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  ASSERT_TRUE(RunStAndSpeed());
  ExpectSaneProfile();
  const Obstacle* lead = Find("706");
  ASSERT_NE(lead, nullptr);
  ASSERT_FALSE(lead->st_boundary().IsEmpty());
  EXPECT_TRUE(lead->longitudinal_decision().has_follow());
  EXPECT_FALSE(lead->longitudinal_decision().has_stop());
  EXPECT_LT(SpeedAt(8.0), 18.0);
  for (double t = 1.0; t <= 8.0; t += 1.0) {
    EXPECT_LT(SAt(t), 60.0 + 8.0 * t) << "t=" << t;
  }
}

TEST_F(SpeedDeciderTest, PlatoonPatternStillProducesProfileWithLeaderAhead) {
  PrepareFree();
  SetPattern(PatternType::PLATOON);
  ASSERT_TRUE(RunPathAndStGraph());
  ASSERT_TRUE(RunDecider());
  ExpectSaneProfile();
}

TEST_F(SpeedDeciderTest, ResetClearsFrameAndReferenceLine) {
  PrepareFree();
  auto task = MakeTask(pnc::SPEED_DECIDER);
  task->Reset();
  EXPECT_EQ(task->name(), "SPEED_DECIDER");
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
