#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

class LaneFollowKeyScenariosTest : public ::testing::Test {
 protected:
  static constexpr int kNearId = 801;
  static constexpr int kFarId = 802;

  void SetUp() override {
    ASSERT_TRUE(E2Scene::Warm(&scene_));
    E2Scene::UseLaneFollow(&scene_);
    config_ = E2Scene::EudmConfig(true).eudm_config().key_scenarios_config();
  }

  void Inject(EudmLatAction lat) {
    auto* data = scene_.frame()->mutable_eudm_data();
    data->clear_action_sequences();
    data->add_action_sequences()->CopyFrom(E2Scene::MakeSequence(lat, EudmLonAction::MODERATE, ""));
  }

  BScene scene_;
  KeyScenariosConfig config_;
};

TEST_F(LaneFollowKeyScenariosTest, EgoLaneObstacleSelected_FarLateralIsNot) {
  scene_.ClearObstacles();
  // Ahead in the ego lane, versus many lane-widths to the left.
  E2Scene::AddCar(&scene_, kNearId, 25.0, 0.0, 5.0);
  E2Scene::AddCar(&scene_, kFarId, 25.0, 40.0, 5.0);
  ASSERT_TRUE(scene_.Build());
  E2Scene::UseLaneFollow(&scene_);
  Inject(EudmLatAction::LANE_KEEPING);
  LaneFollowKeyScenarios scenarios(config_, scene_.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene_.frame()));
  const auto& data = *scene_.frame()->eudm_data();
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(data, std::to_string(kNearId)));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(data, std::to_string(kFarId)));
}

TEST_F(LaneFollowKeyScenariosTest, LeftAndRightPolicies_BuildScenarios) {
  scene_.ClearObstacles();
  E2Scene::AddCar(&scene_, kNearId, 20.0, 0.0, 0.0);
  // Right neighbour, so the left-change attention checks are actually evaluated.
  E2Scene::AddCar(&scene_, 803, 22.0, -3.6, 6.0);
  ASSERT_TRUE(scene_.Build());
  E2Scene::UseLaneFollow(&scene_);
  auto* data = scene_.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_LEFT, EudmLonAction::MODERATE, ""));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  LaneFollowKeyScenarios scenarios(config_, scene_.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene_.frame()));
  EXPECT_GT(scene_.frame()->eudm_data()->key_scenarios_size(), 0);
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene_.frame()->eudm_data(), std::to_string(kNearId)));
}

// Input: the only policy is LANE_CHANGE_RIGHT.
// Expected: the produced scenario is labelled LANE_CHANGE_RIGHT.
// Actual: GetLaneChangeRightScenarios sets LANE_CHANGE_LEFT, so a right-change
// action never pairs with a scenario and is not simulated.
TEST_F(LaneFollowKeyScenariosTest, DISABLED_RightChange_LabelIsRight) {
  scene_.ClearObstacles();
  E2Scene::AddCar(&scene_, kNearId, 20.0, 0.0, 0.0);
  ASSERT_TRUE(scene_.Build());
  E2Scene::UseLaneFollow(&scene_);
  Inject(EudmLatAction::LANE_CHANGE_RIGHT);
  LaneFollowKeyScenarios scenarios(config_, scene_.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene_.frame()));
  ASSERT_GT(scene_.frame()->eudm_data()->key_scenarios_size(), 0);
  EXPECT_EQ(scene_.frame()->eudm_data()->key_scenarios(0).ego_policy_label(),
            EudmLatAction::LANE_CHANGE_RIGHT);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
