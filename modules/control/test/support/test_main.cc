#include "gtest/gtest.h"
#include "support/control_test_env.h"

// Loads control gflags/config paths once per test binary.
class ControlGlobalEnv : public ::testing::Environment {
 public:
  void SetUp() override {
    ASSERT_TRUE(deepway::control::test::ControlTestEnv::InitFlags());
  }
};

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::AddGlobalTestEnvironment(new ControlGlobalEnv);
  return RUN_ALL_TESTS();
}
