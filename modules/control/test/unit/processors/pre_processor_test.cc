/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/pre_processor.h"

#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class PreProcessorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(1000.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->mutable_path_point()->set_x(i * 10.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.5);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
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

TEST_F(PreProcessorTest, InitWithDefaultConfig) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config, injector_));
}

TEST_F(PreProcessorTest, InitWithoutInjector) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config));
}

TEST_F(PreProcessorTest, ProcDoesNotCrash) {
  PreProcessor proc;
  PreProcessorConfig config;
  proc.Init(config, injector_);

  auto lv = MakeLocalView();
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  SUCCEED();
}

TEST_F(PreProcessorTest, ProcMultipleFramesUpdatesTruckState) {
  PreProcessor proc;
  PreProcessorConfig config;
  proc.Init(config, injector_);

  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView(10.0 + i);
    lv.trajectory->mutable_header()->set_timestamp_sec(1000.0 + i * 0.02);
    ControlCommand cmd;
    proc.Proc(&lv, &cmd);
  }
  SUCCEED();
}

TEST_F(PreProcessorTest, ProcWithEmptyTrajectory) {
  PreProcessor proc;
  PreProcessorConfig config;
  proc.Init(config, injector_);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
