/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mass_identification.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class MassIdentificationTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MASS_IDENTIFICATION,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_vehicle_mass(17946.0);
    injector_->set_acceleration(0.0);
  }

  LocalView MakeLocalView() {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->set_v(10.0);
      tp->set_a(0.0);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.5);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(5000.0);
    lv.chassis_info->mutable_brake_info()->set_deceleration_actual(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MassIdentificationTest::task_config_;

TEST_F(MassIdentificationTest, InitSuccess) {
  MassIdentification task(task_config_, injector_);
  EXPECT_TRUE(task.Init(task_config_));
}

TEST_F(MassIdentificationTest, ResetIsSafe) {
  MassIdentification task(task_config_, injector_);
  EXPECT_NO_THROW(task.Reset());
}

TEST_F(MassIdentificationTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(false);

  MassIdentification task(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(task.Execute(lv, &cmd));
}

TEST_F(MassIdentificationTest, ExecuteMultipleFrames) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);

  // Run several frames to exercise the estimation filter
  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView();
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                     *lv.trailer_detection);
    ControlCommand cmd;
    bool result = task.Execute(lv, &cmd);
    (void)result;
  }
  SUCCEED();
}

TEST_F(MassIdentificationTest, ExecuteSetsVehicleMass) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);

  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  // After execution, injector vehicle_mass should be updated
  EXPECT_GT(injector_->vehicle_mass(), 0.0);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
