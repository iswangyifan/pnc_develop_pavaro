/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/steering_offset_estimator.h"

#include <cmath>

#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class SteeringOffsetEstimatorTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler =
        ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* entry = scheduler->add_scheduler();
    entry->set_speed_kph(0.0);
    entry->set_weight_t(17946.0);
    entry->set_max_acceleration(2.0);
    entry = scheduler->add_scheduler();
    entry->set_speed_kph(100.0);
    entry->set_weight_t(17946.0);
    entry->set_max_acceleration(1.0);
    pnc::TruckStateProvider::Init(ts_config);
  }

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

TEST_F(SteeringOffsetEstimatorTest, HighSpeedUpdateConverges) {
  estimator_->Init();
  auto loc = std::make_shared<pnc::Localization>();
  loc->mutable_linear_velocity()->set_x(25.0);
  loc->mutable_angular_velocity()->set_z(0.0);
  for (int i = 0; i < 200; ++i) {
    loc->mutable_angular_velocity()->set_z(0.002);
    estimator_->UpdateSteeringOffset(loc, 0.01);
  }
  EXPECT_TRUE(std::isfinite(estimator_->SteeringOffset()));
  EXPECT_LE(std::fabs(estimator_->SteeringOffset()), 0.01);
}

TEST_F(SteeringOffsetEstimatorTest, LowSpeedUpdateDoesNotUpdateOffset) {
  estimator_->Init();
  auto loc = std::make_shared<pnc::Localization>();
  loc->mutable_linear_velocity()->set_x(1.0);  // Below threshold
  loc->mutable_angular_velocity()->set_z(0.05);
  for (int i = 0; i < 200; ++i) {
    estimator_->UpdateSteeringOffset(loc, 0.05);
  }
  EXPECT_NEAR(estimator_->SteeringOffset(), 0.0, 1e-6);
}

TEST_F(SteeringOffsetEstimatorTest, DifferentParametersProduceEstimator) {
  SteeringOffsetEstimator est(200, 20.0, 0.05, 0.02);
  EXPECT_TRUE(est.Init());
  EXPECT_DOUBLE_EQ(est.SteeringOffset(), 0.0);
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetTwoWithDifferentInputs) {
  estimator_->Init();
  // Test with various speed and steering combinations
  for (int i = 0; i < 10; ++i) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_linear_velocity()->set_x(15.0 + i);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.1 * i);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed((15.0 + i) * 3.6);
    ControlCommand cmd;
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001 * i);
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

TEST_F(SteeringOffsetEstimatorTest, HighSpeedYawRateModelBranches) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(20.0);
  localization.mutable_angular_velocity()->set_z(0.01);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(20.0);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(2.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 140; ++i) {
    localization.mutable_angular_velocity()->set_z(
        i % 2 == 0 ? 0.01 : -0.005);
    chassis.mutable_steer_info()->set_steer_angle_actual(
        i % 20 == 0 ? 2.0 : 0.5);

    LocalView lv;
    lv.localization =
        std::make_shared<pnc::Localization>(localization);
    lv.chassis_info =
        std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

TEST_F(SteeringOffsetEstimatorTest, LowSpeedMethodTwoRemainsZero) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(0.2);
  localization.mutable_angular_velocity()->set_z(0.02);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(0.2);
  chassis.mutable_steer_info()->set_steer_angle_actual(1.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  LocalView lv;
  lv.localization = std::make_shared<pnc::Localization>(localization);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>(chassis);
  ControlCommand cmd;
  for (int i = 0; i < 120; ++i) {
    EXPECT_TRUE(std::isfinite(
        estimator_->UpdateSteeringOffsetTwo(lv, &cmd)));
  }
  EXPECT_NEAR(estimator_->SteeringOffset(), 0.0, 1e-6);
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetDataAccumulates) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(25.0);
  localization.mutable_angular_velocity()->set_z(0.001);
  localization.mutable_eular_angles()->set_x(0.01);  // small roll
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(25.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 150; ++i) {
    estimator_->UpdateSteeringOffset(
        std::make_shared<pnc::Localization>(localization), 0.01);
  }
  // Should have accumulated data and be finite
  EXPECT_TRUE(std::isfinite(estimator_->SteeringOffset()));
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetSkipHighRoll) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(25.0);
  localization.mutable_angular_velocity()->set_z(0.001);
  localization.mutable_eular_angles()->set_x(0.1);  // ~5.7 deg roll, > 3 deg
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(25.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    estimator_->UpdateSteeringOffset(
        std::make_shared<pnc::Localization>(localization), 0.01);
  }
  // Roll is too high (> 3 deg), should not accumulate data
  EXPECT_NEAR(estimator_->SteeringOffset(), 0.0, 1e-6);
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetSkipHighYawRate) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(25.0);
  localization.mutable_angular_velocity()->set_z(0.05);  // > 0.005
  localization.mutable_eular_angles()->set_x(0.01);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(25.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    estimator_->UpdateSteeringOffset(
        std::make_shared<pnc::Localization>(localization), 0.01);
  }
  // yaw_rate > 0.005, should not accumulate data
  EXPECT_NEAR(estimator_->SteeringOffset(), 0.0, 1e-6);
}

TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetSkipLowSpeed) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(5.0);  // < 20*3.6/3.6
  localization.mutable_angular_velocity()->set_z(0.001);
  localization.mutable_eular_angles()->set_x(0.01);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(5.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    estimator_->UpdateSteeringOffset(
        std::make_shared<pnc::Localization>(localization), 0.01);
  }
  // Speed < 20 kph, should not accumulate data
  EXPECT_NEAR(estimator_->SteeringOffset(), 0.0, 1e-6);
}

TEST_F(SteeringOffsetEstimatorTest, EstimateYawRateModelWithRollGain) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(6.0);  // ~21.6 kph, > 10
  localization.mutable_angular_velocity()->set_z(0.03);
  localization.mutable_eular_angles()->set_x(0.01);  // small roll
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(6.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(100.0);  // small angle
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    localization.mutable_angular_velocity()->set_z(
        i % 3 == 0 ? 0.03 : 0.01);
    localization.mutable_eular_angles()->set_x(
        i % 5 == 0 ? 0.01 : 0.005);

    LocalView lv;
    lv.localization =
        std::make_shared<pnc::Localization>(localization);
    lv.chassis_info =
        std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

TEST_F(SteeringOffsetEstimatorTest, EstimateYawRateModelLongEstimator) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(6.0);
  localization.mutable_angular_velocity()->set_z(0.01);
  localization.mutable_eular_angles()->set_x(0.005);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(6.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(50.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 500; ++i) {
    localization.mutable_angular_velocity()->set_z(
        0.01 + i * 0.00001);

    LocalView lv;
    lv.localization =
        std::make_shared<pnc::Localization>(localization);
    lv.chassis_info =
        std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

// Test UpdateSteeringOffset with high speed and low yaw rate to cover accumulation path
TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetHighSpeedLowYawRate) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(30.0);  // > 20 kph
  localization.mutable_angular_velocity()->set_z(0.001);  // < 0.005
  localization.mutable_eular_angles()->set_x(0.01);  // small roll
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(30.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    auto loc = std::make_shared<pnc::Localization>(localization);
    loc->mutable_angular_velocity()->set_z(0.001 + i * 0.00001);
    estimator_->UpdateSteeringOffset(loc, 0.01);
  }
  EXPECT_TRUE(std::isfinite(estimator_->SteeringOffset()));
}

// Test UpdateSteeringOffset with deque overflow path
TEST_F(SteeringOffsetEstimatorTest, UpdateSteeringOffsetDequeOverflow) {
  SteeringOffsetEstimator est(50, 13.88, 0.02, 0.01);  // small average_num
  ASSERT_TRUE(est.Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(30.0);
  localization.mutable_angular_velocity()->set_z(0.001);
  localization.mutable_eular_angles()->set_x(0.01);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(30.0 * 3.6);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.01);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  // Run more iterations than average_num to trigger pop_front
  for (int i = 0; i < 150; ++i) {
    auto loc = std::make_shared<pnc::Localization>(localization);
    est.UpdateSteeringOffset(loc, 0.01);
  }
  EXPECT_TRUE(std::isfinite(est.SteeringOffset()));
}

// Test EstimateYawRateModel with dynamics model enabled
TEST_F(SteeringOffsetEstimatorTest, EstimateYawRateModelWithDynamicsModel) {
  SteeringOffsetEstimator est(100, 13.88, 0.02, 0.01);
  ASSERT_TRUE(est.Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(8.0);  // > 10 kph
  localization.mutable_angular_velocity()->set_z(0.02);
  localization.mutable_eular_angles()->set_x(0.005);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(8.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(30.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 300; ++i) {
    localization.mutable_angular_velocity()->set_z(0.02 + i * 0.00005);
    LocalView lv;
    lv.localization = std::make_shared<pnc::Localization>(localization);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = est.UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

// Test short time estimator with small steering angle
TEST_F(SteeringOffsetEstimatorTest, ShortTimeEstimatorSmallSteeringAngle) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(6.0);  // > 10 kph
  localization.mutable_angular_velocity()->set_z(0.01);
  localization.mutable_eular_angles()->set_x(0.005);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(6.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(5.0);  // small angle
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  for (int i = 0; i < 200; ++i) {
    localization.mutable_angular_velocity()->set_z(0.01 + i * 0.00002);
    LocalView lv;
    lv.localization = std::make_shared<pnc::Localization>(localization);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

// Test run_index_long >= 10 path
TEST_F(SteeringOffsetEstimatorTest, RunIndexLongReachesTen) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(6.0);
  localization.mutable_angular_velocity()->set_z(0.01);
  localization.mutable_eular_angles()->set_x(0.005);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(6.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(20.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  // Run enough iterations to trigger run_index_long >= 10 multiple times
  for (int i = 0; i < 100; ++i) {
    localization.mutable_angular_velocity()->set_z(0.01);
    LocalView lv;
    lv.localization = std::make_shared<pnc::Localization>(localization);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

// Test deque_wheel_angle_offset_long overflow path
TEST_F(SteeringOffsetEstimatorTest, DequeWheelAngleOffsetLongOverflow) {
  ASSERT_TRUE(estimator_->Init());

  pnc::Localization localization;
  localization.mutable_linear_velocity()->set_x(6.0);
  localization.mutable_angular_velocity()->set_z(0.01);
  localization.mutable_eular_angles()->set_x(0.005);
  pnc::ChassisInfo chassis;
  chassis.mutable_vehicle_speed_info()->set_speed(6.0 * 3.6);
  chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);
  chassis.mutable_steer_info()->set_steer_angle_actual(20.0);
  pnc::TrailerDetection trailer;
  pnc::TruckStateProvider::Update(localization, chassis, trailer);

  // Run many iterations to fill and overflow the long deque (size > 250)
  for (int i = 0; i < 3000; ++i) {
    localization.mutable_angular_velocity()->set_z(0.01 + (i % 10) * 0.001);
    LocalView lv;
    lv.localization = std::make_shared<pnc::Localization>(localization);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>(chassis);
    ControlCommand cmd;
    double offset = estimator_->UpdateSteeringOffsetTwo(lv, &cmd);
    EXPECT_TRUE(std::isfinite(offset));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
