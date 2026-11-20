#include "gtest/gtest.h"
#include "support/planning_test_env.h"

// Loads planning gflags/config paths once per test binary.
class PlanningGlobalEnv : public ::testing::Environment {
 public:
  void SetUp() override {
    ASSERT_TRUE(deepway::planning::test::PlanningTestEnv::InitFlags());
  }
};

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::AddGlobalTestEnvironment(new PlanningGlobalEnv);
  return RUN_ALL_TESTS();
}
