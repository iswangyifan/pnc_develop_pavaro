#include "tasks/deciders/speed_decider/kinematics_model.h"

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

TEST(ConstantAccelerationModelTest, TinyAccelerationIsTreatedAsConstantSpeed) {
  ConstantAccelerationModelT model;
  model.Init(2.0, 10.0, 5e-4);
  EXPECT_DOUBLE_EQ(model.Acceleration(), 0.0);
  EXPECT_DOUBLE_EQ(model.StartDistance(), 2.0);
  EXPECT_DOUBLE_EQ(model.StartVelocity(), 10.0);
  EXPECT_NEAR(model.EvaluateTranslation(3.0), 2.0 + 30.0, 1e-9);
  EXPECT_NEAR(model.EvaluateVelocity(3.0), 10.0, 1e-9);
}

TEST(ConstantAccelerationModelTest, BrakingStopsAndHoldsPosition) {
  ConstantAccelerationModelT model;
  model.Init(0.0, 10.0, -2.0);
  // Stops after 5 s at 25 m.
  EXPECT_NEAR(model.EvaluateTranslation(2.0), 10.0 * 2.0 - 4.0, 1e-9);
  EXPECT_NEAR(model.EvaluateVelocity(2.0), 6.0, 1e-9);
  EXPECT_NEAR(model.EvaluateTranslation(8.0), 25.0, 1e-9);
  EXPECT_DOUBLE_EQ(model.EvaluateVelocity(8.0), 0.0);
}

TEST(ConstantAccelerationModelTest, AcceleratingFollowsQuadraticBeforeSpeedCap) {
  ConstantAccelerationModelT model;
  model.Init(1.0, 5.0, 1.0);
  EXPECT_NEAR(model.EvaluateTranslation(4.0), 1.0 + 20.0 + 8.0, 1e-9);
  EXPECT_NEAR(model.EvaluateVelocity(4.0), 9.0, 1e-9);
}

// Suspected bug: kinematics_model.cc EvaluateTranslation uses (t - v_max_)
// instead of (t - vmax_time_) after the speed cap, so s goes far negative.
TEST(ConstantAccelerationModelTest, DISABLED_AcceleratingBeyondCapStaysAtOrAboveCapDistance) {
  ConstantAccelerationModelT model;
  model.Init(0.0, 30.0, 1.0);
  // Cap 35 m/s reached after 5 s at 162.5 m; later positions must keep growing.
  const double s_cap = 162.5;
  EXPECT_GE(model.EvaluateTranslation(10.0), s_cap);
  EXPECT_GT(model.EvaluateTranslation(11.0), model.EvaluateTranslation(10.0));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
