#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/planning_test_env.h"
#include "platoon/lead_vehicle.h"
#include "tasks/deciders/path_decider/path_decider.h"

namespace deepway {
namespace planning {
namespace test {

// Synthetic obstacles on the replay frame; ego lane "45", straight path at l=0.
class PathDeciderObstacleTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scene_.Init());
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(pnc::PATH_DECIDER, &config_));
    scene_.ClearObstacles();
  }

  void Build() {
    ASSERT_TRUE(scene_.Build());
    info_ = scene_.Line("45");
    ASSERT_NE(info_, nullptr);
    SetFrenetPath(info_.get(), 100.0, 0.0);
  }

  // Straight frenet path along the lane at lateral offset l.
  static void SetFrenetPath(ReferenceLineInfo* info, double length, double l) {
    std::vector<pnc::FrenetFramePoint> points;
    for (double s = 0.0; s <= length; s += 1.0) {
      pnc::FrenetFramePoint pt;
      pt.set_s(s);
      pt.set_l(l);
      points.push_back(pt);
    }
    info->mutable_path_data()->set_frenet_points(points);
  }

  static BScene::Obs Car(int id, double x, double y) {
    BScene::Obs obs;
    obs.id = id;
    obs.x = x;
    obs.y = y;
    return obs;
  }

  bool RunDecider() {
    PathDecider decider(config_, scene_.internal_ptr());
    return decider.Process(info_, scene_.frame());
  }

  const Obstacle* Find(const std::string& id) { return info_->path_decision()->Find(id); }

  BScene scene_;
  pnc::TaskConfig config_;
  std::shared_ptr<ReferenceLineInfo> info_;
};

TEST_F(PathDeciderObstacleTest, StaticObstacleOnRightGetsLeftNudge) {
  scene_.AddObstacle(Car(1, 30.0, -3.0));
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("1");
  ASSERT_NE(obs, nullptr);
  ASSERT_TRUE(obs->lateral_decision().has_nudge());
  EXPECT_EQ(obs->lateral_decision().nudge().type(), ObjectNudge::LEFT_NUDGE);
}

TEST_F(PathDeciderObstacleTest, StaticObstacleOnLeftGetsRightNudge) {
  scene_.AddObstacle(Car(2, 30.0, 3.0));
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("2");
  ASSERT_NE(obs, nullptr);
  ASSERT_TRUE(obs->lateral_decision().has_nudge());
  EXPECT_EQ(obs->lateral_decision().nudge().type(), ObjectNudge::RIGHT_NUDGE);
}

TEST_F(PathDeciderObstacleTest, LaterallyFarObstacleIsIgnored) {
  scene_.AddObstacle(Car(3, 30.0, -7.0));
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("3");
  ASSERT_NE(obs, nullptr);
  EXPECT_TRUE(obs->lateral_decision().has_ignore());
  EXPECT_FALSE(obs->lateral_decision().has_nudge());
}

TEST_F(PathDeciderObstacleTest, ObstacleBehindTruckFrontIsIgnoredBothWays) {
  scene_.AddObstacle(Car(4, -10.0, -3.0));
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("4");
  ASSERT_NE(obs, nullptr);
  EXPECT_TRUE(obs->longitudinal_decision().has_ignore());
  EXPECT_TRUE(obs->lateral_decision().has_ignore());
}

TEST_F(PathDeciderObstacleTest, ObstacleOnPathGetsNoDecisionOnRegularPath) {
  scene_.AddObstacle(Car(5, 30.0, -1.0));
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("5");
  ASSERT_NE(obs, nullptr);
  EXPECT_FALSE(obs->longitudinal_decision().has_stop());
  EXPECT_FALSE(obs->lateral_decision().has_nudge());
}

TEST_F(PathDeciderObstacleTest, ObstacleOnPathGetsStopOnNonRegularPath) {
  scene_.AddObstacle(Car(6, 30.0, -1.0));
  Build();
  info_->mutable_path_data()->set_label("fallback");
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("6");
  ASSERT_NE(obs, nullptr);
  ASSERT_TRUE(obs->longitudinal_decision().has_stop());
  EXPECT_EQ(obs->longitudinal_decision().stop().obstacle_stop_type(),
            ObstacleStopType::BLOCK);
}

TEST_F(PathDeciderObstacleTest, BlockingObstacleAheadGetsStopDecision) {
  scene_.AddObstacle(Car(7, 30.0, 0.0));
  Build();
  info_->SetBlockingObstacle("7");
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("7");
  ASSERT_NE(obs, nullptr);
  ASSERT_TRUE(obs->longitudinal_decision().has_stop());
  EXPECT_FLOAT_EQ(obs->longitudinal_decision().stop().distance_m(),
                  -config_.path_decider_config().stop_distance());
}

TEST_F(PathDeciderObstacleTest, BlockingObstacleBehindFrontFallsBackToIgnore) {
  scene_.AddObstacle(Car(8, -10.0, 0.0));
  Build();
  info_->SetBlockingObstacle("8");
  ASSERT_TRUE(RunDecider());
  const Obstacle* obs = Find("8");
  ASSERT_NE(obs, nullptr);
  EXPECT_FALSE(obs->longitudinal_decision().has_stop());
  EXPECT_TRUE(obs->longitudinal_decision().has_ignore());
}

TEST_F(PathDeciderObstacleTest, MovingObstacleOutsidePathRangeIsIgnored) {
  BScene::Obs obs = Car(9, 250.0, -3.0);
  obs.speed = 5.0;
  obs.is_static = false;
  scene_.AddObstacle(obs);
  Build();
  SetFrenetPath(info_.get(), 50.0, 0.0);
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("9");
  if (found != nullptr) {
    EXPECT_TRUE(found->IsIgnore() || !found->lateral_decision().has_nudge());
  }
}

TEST_F(PathDeciderObstacleTest, MovingObstacleIsNotDecidedByStaticLogic) {
  BScene::Obs obs = Car(10, 30.0, -3.0);
  obs.speed = 5.0;
  obs.is_static = false;
  scene_.AddObstacle(obs);
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("10");
  ASSERT_NE(found, nullptr);
  EXPECT_FALSE(found->lateral_decision().has_nudge());
  EXPECT_FALSE(found->longitudinal_decision().has_stop());
}

TEST_F(PathDeciderObstacleTest, OccObstacleIsSkipped) {
  scene_.AddOccBox(25.0, 35.0, -3.5, -2.5);
  Build();
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("occ_0");
  ASSERT_NE(found, nullptr);
  EXPECT_FALSE(found->lateral_decision().has_nudge());
}

TEST_F(PathDeciderObstacleTest, EmptyFrenetPathFailsDecision) {
  Build();
  info_->mutable_path_data()->set_frenet_points({});
  EXPECT_FALSE(RunDecider());
}

TEST_F(PathDeciderObstacleTest, AlreadyIgnoredObstacleKeepsDecision) {
  scene_.AddObstacle(Car(11, 30.0, -3.0));
  Build();
  ObjectDecisionType ignore;
  ignore.mutable_ignore();
  info_->path_decision()->SetLongitudinalDecision("11", ignore);
  info_->path_decision()->SetLateralDecision("11", ignore);
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("11");
  ASSERT_NE(found, nullptr);
  EXPECT_FALSE(found->lateral_decision().has_nudge());
}

TEST_F(PathDeciderObstacleTest, ExistingStopDecisionIsKept) {
  scene_.AddObstacle(Car(12, 30.0, -3.0));
  Build();
  ObjectDecisionType stop;
  stop.mutable_stop();
  info_->path_decision()->SetLongitudinalDecision("12", stop);
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("12");
  ASSERT_NE(found, nullptr);
  EXPECT_TRUE(found->longitudinal_decision().has_stop());
  EXPECT_FALSE(found->lateral_decision().has_nudge());
}

TEST_F(PathDeciderObstacleTest, PlatoonFollowIgnoresStaticObstacleBeyondLeader) {
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  const auto leader = LeadVehicle::Instance()->current_path_point();
  scene_.AddObstacle(Car(13, leader.x() + 30.0, leader.y()));
  Build();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("13");
  ASSERT_NE(found, nullptr);
  EXPECT_FALSE(found->lateral_decision().has_nudge());
  EXPECT_FALSE(found->longitudinal_decision().has_stop());
}

TEST_F(PathDeciderObstacleTest, PlatoonFollowStillDecidesObstacleBesideLeader) {
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  const auto leader = LeadVehicle::Instance()->current_path_point();
  // Same lateral band as the leader but behind its front: not "beyond".
  scene_.AddObstacle(Car(14, leader.x() - 20.0, leader.y() - 3.0));
  Build();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_TRUE(RunDecider());
  const Obstacle* found = Find("14");
  ASSERT_NE(found, nullptr);
  EXPECT_TRUE(found->lateral_decision().has_nudge() ||
              found->lateral_decision().has_ignore());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
