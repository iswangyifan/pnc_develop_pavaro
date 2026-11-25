#include "patterns/l2_plus/level_two_plus_pattern.h"
#include "patterns/pattern.h"
#include "patterns/pattern_manager.h"

#include "common/planning_gflags/planning_gflags.h"
#include "common/trajectory/discretized_trajectory.h"
#include "gtest/gtest.h"
#include "planning.h"
#include "scenarios/scenario.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Base Pattern and the L2+ pattern. ScenarioFactory is up so Init can run.
class PatternBase : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(PlanningTestEnv::InitFlags());
    planning_ = std::make_unique<Planning>();
    ASSERT_TRUE(planning_->Init(PlanningTestEnv::PlanningConfigPath()));
    internal_ = std::make_shared<PlanningInternal>();
    internal_->Init();
  }

  static PatternConfig Load(const std::string& path) {
    PatternConfig config;
    EXPECT_TRUE(Pattern::LoadConfig(path, &config));
    return config;
  }

  std::unique_ptr<Planning> planning_;
  std::shared_ptr<PlanningInternal> internal_;
};

// A missing file fails the load. A real file loads, and StatusTrans mirrors
// the scenario status. The base Process only stores the frame and finishes.
TEST_F(PatternBase, LoadStatusAndBaseProcess) {
  PatternConfig missing;
  EXPECT_FALSE(Pattern::LoadConfig("/no/such/pattern.pb.txt", &missing));

  Pattern pattern(Load(FLAGS_pattern_autonomy_config_file), internal_);
  EXPECT_EQ(pattern.StatusTrans(Scenario::Status::FINISHED), Pattern::Status::FINISHED);
  EXPECT_EQ(pattern.StatusTrans(Scenario::Status::PROCESSING),
            Pattern::Status::PROCESSING);
  EXPECT_EQ(pattern.StatusTrans(Scenario::Status::UNKNOWN), Pattern::Status::UNKNOWN);

  DiscretizedTrajectory trajectory;
  EXPECT_EQ(pattern.Process(nullptr, &trajectory), Pattern::Status::FINISHED);
  EXPECT_EQ(pattern.pattern_type(), PatternType::AUTONOMY);
}

// RegisterPatterns fails on the first file, but Init still returns true.
TEST_F(PatternBase, ManagerInitIgnoresMissingAutonomyConfig) {
  const std::string saved = FLAGS_pattern_autonomy_config_file;
  FLAGS_pattern_autonomy_config_file = "/no/such/autonomy.pb.txt";
  PatternManager manager;
  EXPECT_TRUE(manager.Init(internal_));
  EXPECT_NE(manager.current_pattern(), nullptr);
  FLAGS_pattern_autonomy_config_file = saved;
}

// Autonomy loads, then the platoon file fails. Init still returns true.
TEST_F(PatternBase, ManagerInitReportsMissingPlatoonConfig) {
  const std::string saved = FLAGS_pattern_platoon_config_file;
  FLAGS_pattern_platoon_config_file = "/no/such/platoon.pb.txt";
  PatternManager manager;
  EXPECT_TRUE(manager.Init(internal_));
  FLAGS_pattern_platoon_config_file = saved;
}

// Ctor and Init ask for ADAPTIVE_CRUISE. CreateScenario has no such case and
// returns nullptr, so Process would dereference current_scenario_.
TEST_F(PatternBase, LevelTwoPlusInitLeavesCruiseScenarioNull) {
  // InitFlags does not rewrite this path, so load it from the config tree.
  const std::string path =
      PlanningTestEnv::ConfigPath("planning/patterns/level_two_plus_pattern_config.pb.txt");
  LevelTwoPlusPattern pattern(Load(path), internal_);
  EXPECT_TRUE(pattern.Init(internal_));
  EXPECT_EQ(pattern.pattern_type(), PatternType::L2_PLUS);
}

// Input: LevelTwoPlusPattern after Init, Process(nullptr).
// Expected: adaptive-cruise scenario runs.
// Actual: ScenarioFactory::CreateScenario(ADAPTIVE_CRUISE) returns nullptr,
// so Process dereferences current_scenario_.
TEST_F(PatternBase, DISABLED_ProcessRunsAdaptiveCruise) {
  const std::string path =
      PlanningTestEnv::ConfigPath("planning/patterns/level_two_plus_pattern_config.pb.txt");
  LevelTwoPlusPattern pattern(Load(path), internal_);
  ASSERT_TRUE(pattern.Init(internal_));
  DiscretizedTrajectory trajectory;
  pattern.Process(nullptr, &trajectory);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
