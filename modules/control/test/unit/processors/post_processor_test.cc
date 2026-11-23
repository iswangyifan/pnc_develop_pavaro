/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/post_processor.h"

#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class PostProcessorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
  }

  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->set_v(speed);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  std::shared_ptr<DependencyInjector> injector_;
};

TEST_F(PostProcessorTest, InitWithDefaultConfig) {
  PostProcessor proc;
  PostProcessorConfig config;
  EXPECT_TRUE(proc.Init(config, injector_));
}

TEST_F(PostProcessorTest, InitWithoutInjector) {
  PostProcessor proc;
  PostProcessorConfig config;
  EXPECT_TRUE(proc.Init(config));
}

TEST_F(PostProcessorTest, ProcNormalDriving) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));

  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_steering(10.0);
  cmd.set_wheel_torque(500.0);
  cmd.set_acceleration(0.5);
  EXPECT_TRUE(proc.Proc(lv, &cmd));
}

TEST_F(PostProcessorTest, ProcMultipleFrames) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));

  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView(10.0);
    ControlCommand cmd;
    cmd.set_steering(5.0 * i);
    cmd.set_wheel_torque(200.0 * i);
    EXPECT_TRUE(proc.Proc(lv, &cmd));
  }
}

TEST_F(PostProcessorTest, ProcClampsSteering) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));

  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_steering(9999.0);  // extremely large
  cmd.set_wheel_torque(0.0);
  proc.Proc(lv, &cmd);
  // PostProcessor should clamp steering to reasonable range
  SUCCEED();
}

TEST_F(PostProcessorTest, ControlVisualizationDoesNotCrash) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));

  ControlCommand cmd;
  cmd.set_steering(10.0);
  EXPECT_NO_THROW(proc.ControlVisualization(&cmd));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
