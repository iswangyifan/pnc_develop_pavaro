#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "common/planning_gflags/planning_gflags.h"
#include "scenarios/adaptive_cruise/adaptive_cruise_scenario.h"
#include "scenarios/integrated_cruise/integrated_cruise_scenario.h"
#include "scenarios/interactive/interactive_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/vehicle_follow/vehicle_follow_scenario.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Thin scenarios: default stage only, plus an empty frame. The task
// pipeline is not run on a real reference line.
class ThinScenarioTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(8)); }

  template <typename ScenarioT>
  std::unique_ptr<ScenarioT> Open(const std::string& file) {
    pnc::ScenarioConfig config;
    if (!Scenario::LoadConfig(file, &config)) {
      return nullptr;
    }
    configs_.push_back(config);
    auto internal = scn_.internal();
    auto scenario = std::make_unique<ScenarioT>(configs_.back(), internal);
    if (!scenario->Init()) {
      return nullptr;
    }
    return scenario;
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
  std::vector<pnc::ScenarioConfig> configs_;
};

TEST_F(ThinScenarioTest, Ramp_DefaultStage_EmptyFrameUnknown) {
  auto scenario = Open<RampScenario>(FLAGS_scenario_ramp_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::RAMP_DEFAULT_STAGE);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
}

TEST_F(ThinScenarioTest, VehicleFollow_DefaultStage_EmptyFrameUnknown) {
  auto scenario = Open<VehicleFollowScenario>(FLAGS_scenario_vehicle_follow_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::VEHICLE_FOLLOW_STAGE);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
}

TEST_F(ThinScenarioTest, VehicleFollow_RealFrame_Processes) {
  ASSERT_TRUE(scn_.Build());
  auto scenario =
      Open<VehicleFollowScenario>(FLAGS_scenario_vehicle_follow_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->Process(scn_.frame(), &trajectory_),
            Scenario::Status::PROCESSING);
}

TEST_F(ThinScenarioTest, AdaptiveCruise_RealFrame_ExercisesPipeline) {
  ASSERT_TRUE(scn_.Build());
  auto scenario =
      Open<AdaptiveCruiseScenario>(FLAGS_scenario_adaptive_cruise_config_file);
  ASSERT_NE(scenario, nullptr);
  const auto status = scenario->Process(scn_.frame(), &trajectory_);
  EXPECT_TRUE(status == Scenario::Status::PROCESSING ||
              status == Scenario::Status::UNKNOWN);
}

TEST_F(ThinScenarioTest, IntegratedCruise_RealFrame_Processes) {
  ASSERT_TRUE(scn_.Build());
  auto scenario = Open<IntegratedCruiseScenario>(
      FLAGS_scenario_integrated_cruise_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->Process(scn_.frame(), &trajectory_),
            Scenario::Status::PROCESSING);
}

TEST_F(ThinScenarioTest, AdaptiveCruise_DefaultStage_EmptyFrameUnknown) {
  auto scenario =
      Open<AdaptiveCruiseScenario>(FLAGS_scenario_adaptive_cruise_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::ADAPTIVE_CRUISE_STAGE);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
}

TEST_F(ThinScenarioTest, IntegratedCruise_DefaultStage_EmptyFrameUnknown) {
  auto scenario = Open<IntegratedCruiseScenario>(
      FLAGS_scenario_integrated_cruise_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::INTEGRATED_CRUISE_STAGE);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
}

TEST_F(ThinScenarioTest, Interactive_DefaultStage_EmptyFrameKeepsProcessing) {
  // InteractiveStage always runs its tasks. The Frame* task entry does not
  // look at reference lines, so an empty frame still returns PROCESSING.
  auto scenario = Open<InteractivaScenario>(FLAGS_scenario_interactive_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::INTERACTIVE_DEFAULT_STAGE);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::INTERACTIVE_DEFAULT_STAGE);
}

// Input: InteractivaScenario::Process(nullptr).
// Expected: Stage::Process documents ERROR for a null frame, so the
// scenario status is UNKNOWN.
// Actual: InteractiveStage ignores that return. Both tasks implement
// Process(Frame*) as success, so the scenario stays PROCESSING.
TEST_F(ThinScenarioTest, DISABLED_Interactive_NullFrame_ReturnsUnknown) {
  auto scenario = Open<InteractivaScenario>(FLAGS_scenario_interactive_config_file);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->Process(nullptr, &trajectory_), Scenario::Status::UNKNOWN);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
