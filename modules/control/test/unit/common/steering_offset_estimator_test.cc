/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/steering_offset_estimator.h"

#include <cmath>

#include "common/local_view.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class SteeringOffsetEstimatorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    estimator_ = std::make_unique<SteeringOffsetEstimator>(
        /*average_num=*/100, /*vel_thres=*/13.88,
        /*steer_thres=*/0.02, /*offset_limit=*/0.01);
  }

  std::unique_ptr<SteeringOffsetEstimator> estimator_;
};

TEST_F(SteeringOffsetEstimatorTest, InitSuccess) {
  EXPECT_TRUE(estimator_->Init());
}

TEST_F(SteeringOffsetEstimatorTest, InitialOffsetIsZero) {
  estimator_->Init();
  EXPECT_DOUBLE_EQ(estimator_->SteeringOffset(), 0.0);
}

TEST_F(SteeringOffsetEstimatorTest, OffsetClampedByLimit) {
  SteeringOffsetEstimator est(100, 13.88, 0.02, 0.005);
  est.Init();
  // The offset should always be within [-limit, +limit]
  EXPECT_LE(std::fabs(est.SteeringOffset()), 0.005);
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetDoesNotCrash) {
  estimator_->Init();
  auto loc = std::make_shared<pnc::Localization>();
  loc->mutable_linear_velocity()->set_x(20.0);
  loc->mutable_angular_velocity()->set_z(0.01);
  // Should not crash even with minimal data
  estimator_->UpdateSteeringOffset(loc, 0.01);
  EXPECT_TRUE(std::isfinite(estimator_->SteeringOffset()));
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetTwoReturnsFinite) {
  estimator_->Init();
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_linear_velocity()->set_x(20.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.1);
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(20.0);
  ControlCommand cmd;
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
  EXPECT_TRUE(std::isfinite(offset));
}

TEST_F(SteeringOffsetEstimatorTest, MultipleUpdatesRemainStable) {
  estimator_->Init();
  auto loc = std::make_shared<pnc::Localization>();
  loc->mutable_linear_velocity()->set_x(20.0);
  for (int i = 0; i < 50; ++i) {
    loc->mutable_angular_velocity()->set_z(0.001 * (i % 2 == 0 ? 1 : -1));
    estimator_->UpdateSteeringOffset(loc, 0.005);
  }
  EXPECT_TRUE(std::isfinite(estimator_->SteeringOffset()));
  EXPECT_LE(std::fabs(estimator_->SteeringOffset()), 0.01);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
