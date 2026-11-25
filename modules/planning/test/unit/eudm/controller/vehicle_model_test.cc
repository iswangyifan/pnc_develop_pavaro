#include "tasks/deciders/eudm/controller/vehicle_model.h"

#include <cmath>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class VehicleModelTest : public ::testing::Test {
 protected:
  static VehicleModel::State MakeState(double x, double y, double theta, double v) {
    VehicleModel::State s;
    s << x, y, theta, v;
    return s;
  }
  static VehicleModel::Control MakeControl(double a, double delta) {
    VehicleModel::Control c;
    c << a, delta;
    return c;
  }
};

TEST_F(VehicleModelTest, Init_RejectsZeroWheelbase) {
  VehicleModel model;
  EXPECT_FALSE(model.Init(0.0));
  EXPECT_TRUE(model.Init(3.8));
}

TEST_F(VehicleModelTest, Uninitialized_StateUnchanged) {
  VehicleModel model;
  const auto s0 = MakeState(1.0, 2.0, 0.3, 5.0);
  const auto s1 = model.UpdateState(s0, MakeControl(1.0, 0.1), 0.1);
  EXPECT_TRUE(s1.isApprox(s0));
}

TEST_F(VehicleModelTest, StraightAcceleration_MatchesKinematics) {
  VehicleModel model;
  ASSERT_TRUE(model.Init(3.8));
  const double theta = 0.5;
  const auto s1 = model.UpdateState(MakeState(0.0, 0.0, theta, 10.0), MakeControl(2.0, 0.0), 0.5);
  const double dist = 10.0 * 0.5 + 0.5 * 2.0 * 0.25;
  EXPECT_NEAR(s1(0), dist * std::cos(theta), 1e-9);
  EXPECT_NEAR(s1(1), dist * std::sin(theta), 1e-9);
  EXPECT_NEAR(s1(2), theta, 1e-12);
  EXPECT_NEAR(s1(3), 11.0, 1e-12);
}

// Constant steer at constant speed: yaw rate v * tan(delta) / L, point stays on the circle.
TEST_F(VehicleModelTest, ConstantSteer_FollowsCircle) {
  VehicleModel model;
  const double L = 4.0;
  ASSERT_TRUE(model.Init(L));
  const double delta = 0.1;
  const double radius = L / std::tan(delta);
  auto s = MakeState(0.0, 0.0, 0.0, 8.0);
  for (int i = 0; i < 20; ++i) s = model.UpdateState(s, MakeControl(0.0, delta), 0.1);
  EXPECT_NEAR(s(2), 8.0 * 2.0 * std::tan(delta) / L, 1e-6);
  EXPECT_NEAR(std::hypot(s(0), s(1) - radius), radius, 1e-3);
}

TEST_F(VehicleModelTest, HardBrake_SpeedFlooredAtZero) {
  VehicleModel model;
  ASSERT_TRUE(model.Init(3.8));
  const auto s1 = model.UpdateState(MakeState(0.0, 0.0, 0.0, 1.0), MakeControl(-5.0, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(s1(3), 0.0);
  EXPECT_GE(s1(0), 0.0) << "vehicle must not move backward";
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
