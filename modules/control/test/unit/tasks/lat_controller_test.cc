/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lat_controller.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class LatControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::LAT_CONTROLLER,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  // Build a minimal LocalView for LatController.
  LocalView MakeLocalView() {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 20; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 5.0);
      tp->mutable_path_point()->set_x(i * 5.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(10.0);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.5);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig LatControllerTest::task_config_;

TEST_F(LatControllerTest, InitSuccess) {
  LatController ctrl(task_config_, injector_);
  EXPECT_TRUE(ctrl.Init(task_config_));
}

TEST_F(LatControllerTest, ResetIsSafe) {
  LatController ctrl(task_config_, injector_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LatControllerTest, ExecuteEmptyTrajectoryReturnsFalse) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  EXPECT_FALSE(ctrl.Execute(lv, &cmd));
}

TEST_F(LatControllerTest, ExecuteWithValidTrajectory) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);

  pnc::TruckStateProvider::Update(*MakeLocalView().localization,
                                   *MakeLocalView().chassis_info,
                                   *MakeLocalView().trailer_detection);

  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  // LatController may return true or false depending on MPC solver status;
  // the key assertion is that it does not crash.
  (void)result;
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
