#include "tasks/deciders/eudm/eudm.h"

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

class EudmProcessTest : public ::testing::Test {
 protected:
  static std::shared_ptr<PlanningInternal> MakeInternal() {
    auto internal = std::make_shared<PlanningInternal>();
    internal->Init();
    return internal;
  }
};

TEST_F(EudmProcessTest, DisabledConfig_ReturnsTrueWithoutLaneChange) {
  auto internal = MakeInternal();
  E2Scene::SeedLaneChangeStatus(internal.get(), EudmLaneChangeStatus::LANE_KEEP, "45", 0,
                                "45", 0);
  const pnc::TaskConfig config = E2Scene::EudmConfig(false);
  EUDM eudm(config, internal);
  // Disabled returns before any decision write, even with null inputs.
  EXPECT_TRUE(eudm.Process(nullptr, nullptr));
  EXPECT_EQ(internal->planning_status().eudm_status().eudm_lane_change_statue().status(),
            EudmLaneChangeStatus::LANE_KEEP);
}

TEST_F(EudmProcessTest, NullInputs_ReturnFalse) {
  auto internal = MakeInternal();
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  EUDM eudm(config, internal);
  EXPECT_FALSE(eudm.Process(nullptr, nullptr));
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  auto line = E2Scene::EgoLine(&scene);
  ASSERT_NE(line, nullptr);
  EXPECT_FALSE(eudm.Process(line, nullptr));
  EXPECT_FALSE(eudm.Process(nullptr, scene.frame()));
}

TEST_F(EudmProcessTest, UnsupportedScenario_InitDoesNotCrash) {
  // VEHICLE_FOLLOW is outside the lane-follow switch, so Init takes the error arm.
  auto internal = MakeInternal();
  internal->mutable_planning_status()->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::VEHICLE_FOLLOW);
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  EUDM eudm(config, internal);
  eudm.Init(config);
  eudm.Reset();
}

TEST_F(EudmProcessTest, EnabledOnWarmedFrame_ProducesFutures) {
  // cases.json: a normal frame must keep EUDM futures > 0 (no empty decision).
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  E2Scene::UsePlatoon(&scene);
  auto line = E2Scene::EgoLine(&scene);
  ASSERT_NE(line, nullptr);
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  EUDM eudm(config, scene.internal_ptr());
  eudm.Init(config);
  FLAGS_enable_eudm_debug_print = true;
  EXPECT_TRUE(eudm.Process(line, scene.frame()));
  FLAGS_enable_eudm_debug_print = false;
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
  EXPECT_GT(scene.frame()->eudm_data()->action_sequences_size(), 0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
