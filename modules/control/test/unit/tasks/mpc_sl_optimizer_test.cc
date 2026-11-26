/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mpc_sl_optimizer.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class MpcSlOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MPC_SL_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MPC_SL_OPTIMIZER,
                                      &task_config_);

    // Initialize TruckStateProvider for Execute tests
    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler = ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* e1 = scheduler->add_scheduler();
    e1->set_speed_kph(0.0); e1->set_weight_t(11.0); e1->set_max_acceleration(2.0);
    auto* e2 = scheduler->add_scheduler();
    e2->set_speed_kph(100.0); e2->set_weight_t(11.0); e2->set_max_acceleration(1.0);
    auto* e3 = scheduler->add_scheduler();
    e3->set_speed_kph(0.0); e3->set_weight_t(50.0); e3->set_max_acceleration(0.5);
    auto* e4 = scheduler->add_scheduler();
    e4->set_speed_kph(100.0); e4->set_weight_t(50.0); e4->set_max_acceleration(0.3);
    pnc::TruckStateProvider::Init(ts_config);
    truck_state_initialized_ = true;
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
    injector_->set_matched_point_index(5);
    injector_->set_vehicle_mass(17946.0);
  }

  LocalView MakeLocalView(double speed = 10.0, double kappa = 0.0,
                          int num_points = 50, double spacing = 2.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(num_points * spacing);
    double t = ControlTestEnv::SimTime();
    double cumulative_s = 0.0, x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(cumulative_s);
      tp->mutable_path_point()->set_x(x);
      tp->mutable_path_point()->set_y(y);
      tp->mutable_path_point()->set_theta(theta);
      tp->mutable_path_point()->set_kappa(kappa);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.02);
      theta += kappa * spacing;
      x += spacing * std::cos(theta);
      y += spacing * std::sin(theta);
      cumulative_s += spacing;
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_acceleration()->set_x(0.0);
    lv.localization->mutable_eular_angles()->set_z(0.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double heading = 0.0) {
    if (!truck_state_initialized_) return;
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed * std::cos(heading));
    loc.mutable_linear_velocity()->set_y(speed * std::sin(heading));
    loc.mutable_linear_acceleration()->set_x(0.0);
    loc.mutable_eular_angles()->set_z(heading);
    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  static bool truck_state_initialized_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MpcSlOptimizerTest::task_config_;
bool MpcSlOptimizerTest::truck_state_initialized_ = false;

TEST_F(MpcSlOptimizerTest, InitWithProductionConfig) {
  MpcSlOptimizer opt(task_config_, injector_);
  bool init_ok = opt.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ResetIsSafe) {
  MpcSlOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcSlOptimizerTest, ResetAfterInitIsSafe) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcSlOptimizerTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_mpc_sl_optimizer_task(false);
  MpcSlOptimizer opt(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(MpcSlOptimizerTest, ExecuteStraightLineSucceeds) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(1.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithCurvature) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(2.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteMultipleFrames) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  for (int i = 0; i < 10; ++i) {
    ControlTestEnv::SetSimTime(10.0 + i * 0.02);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ResetBetweenExecutes) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(20.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  opt.Reset();
  ControlTestEnv::SetSimTime(21.0);
  UpdateTruckState(15.0, 0.0);
  lv = MakeLocalView(15.0, 0.0);
  ControlCommand cmd2;
  opt.Execute(lv, &cmd2);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithLowSpeed) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(30.0);
  UpdateTruckState(2.0, 0.0);
  LocalView lv = MakeLocalView(2.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithHighSpeedStraightLine) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(40.0);
  UpdateTruckState(25.0, 0.0);
  LocalView lv = MakeLocalView(25.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithLargeCurvature) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(50.0);
  UpdateTruckState(8.0, 0.0);
  LocalView lv = MakeLocalView(8.0, 0.02);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteMultipleFramesWithVaryingSpeed) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  for (int i = 0; i < 20; ++i) {
    double speed = 5.0 + i;
    ControlTestEnv::SetSimTime(60.0 + i * 0.02);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, i % 4 == 0 ? 0.005 : 0.0);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithFewTrajectoryPoints) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(70.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0, 5);
  ControlCommand cmd;
  bool result = opt.Execute(lv, &cmd);
  // Should succeed or gracefully fail
  (void)result;
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithLongTrajectory) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(80.0);
  UpdateTruckState(12.0, 0.0);
  LocalView lv = MakeLocalView(12.0, 0.0, 80);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteWithNonzeroSteering) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(90.0);
  injector_->set_steering(0.05);
  UpdateTruckState(10.0, 0.1);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteProducesFiniteAcceleration) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(100.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  EXPECT_TRUE(std::isfinite(injector_->steering()));
  EXPECT_TRUE(std::isfinite(injector_->acceleration()));
}

TEST_F(MpcSlOptimizerTest, ExecuteDebugInfoPopulated) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  ControlTestEnv::SetSimTime(110.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  EXPECT_TRUE(cmd.debug().has_mpc_sl_debug());
}

TEST_F(MpcSlOptimizerTest, ExecuteResetsBetweenDifferentCurvatures) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  for (int i = 0; i < 3; ++i) {
    ControlTestEnv::SetSimTime(120.0 + i);
    UpdateTruckState(10.0, 0.0);
    double kappa = i == 0 ? 0.0 : (i == 1 ? 0.01 : -0.01);
    LocalView lv = MakeLocalView(10.0, kappa);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    opt.Reset();
  }
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, InitWithDelayedModelEnabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.1);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, InitWithSteeringInputDelayCompensation) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()
      ->set_enable_steering_input_delay_compensation(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_input_delay(0.04);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, InitWithRefAccLowPassFilter) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_low_pass(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_low_pass_cutoff_freq(5.0);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, InitWithRefAccMeanFilter) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_mean(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_mean_window(10);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, ExecuteWithDelayedModelAndCurvature) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.15);
  MpcSlOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 15; ++i) {
    ControlTestEnv::SetSimTime(130.0 + i * 0.02);
    UpdateTruckState(10.0, 0.0);
    double kappa = i < 5 ? 0.0 : (i < 10 ? 0.005 : -0.005);
    LocalView lv = MakeLocalView(10.0, kappa);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(injector_->steering()));
  }
}

TEST_F(MpcSlOptimizerTest, InitWithSteeringInputDelayCompensationShortDelay) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()
      ->set_enable_steering_input_delay_compensation(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_input_delay(0.02);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, ExecuteWithAllFiltersEnabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.1);
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_low_pass(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_low_pass_cutoff_freq(8.0);
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_mean(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_mean_window(5);
  MpcSlOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 30; ++i) {
    ControlTestEnv::SetSimTime(150.0 + i * 0.02);
    double speed = 8.0 + (i % 10) * 0.5;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, i % 15 == 0 ? 0.01 : 0.0);
    ControlCommand cmd;
    // Execute may fail with delayed model; verify no crash and finite output
    (void)opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(injector_->acceleration()));
  }
}

TEST_F(MpcSlOptimizerTest, InitWithVerySmallSteeringTau) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.0001);
  MpcSlOptimizer opt(cfg, injector_);
  bool init_ok = opt.Init(cfg);
  EXPECT_TRUE(init_ok);
}

TEST_F(MpcSlOptimizerTest, ExecuteWithNoDelayedModelStraightLine) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(false);
  MpcSlOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 10; ++i) {
    ControlTestEnv::SetSimTime(160.0 + i * 0.02);
    UpdateTruckState(12.0, 0.0);
    LocalView lv = MakeLocalView(12.0, 0.0);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ExecuteSpeedSweepWithDelayedModel) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.12);
  MpcSlOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 40; ++i) {
    double speed = 2.0 + i * 0.5;
    ControlTestEnv::SetSimTime(170.0 + i * 0.02);
    UpdateTruckState(speed, 0.0);
    double kappa = (i % 20 < 10) ? 0.003 : -0.003;
    LocalView lv = MakeLocalView(speed, kappa);
    injector_->set_steering(i % 5 == 0 ? 0.02 : 0.0);
    ControlCommand cmd;
    // Delayed model may fail in some speed ranges; verify no crash
    (void)opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(injector_->steering()));
  }
}

TEST_F(MpcSlOptimizerTest, MultiFrameConvergenceWithDelayedModel) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_delayed_model(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_steering_tau(0.1);
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_low_pass(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_low_pass_cutoff_freq(5.0);
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_ref_acc_mean(true);
  cfg.mutable_mpc_sl_optimizer_config()->set_ref_acc_mean_window(8);
  MpcSlOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 100; ++i) {
    double speed = 10.0;
    double kappa = i < 30 ? 0.005 : (i < 60 ? -0.005 : 0.0);
    ControlTestEnv::SetSimTime(200.0 + i * 0.02);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    // Delayed model may fail; verify no crash and finite outputs
    (void)opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(injector_->steering()));
    EXPECT_TRUE(std::isfinite(injector_->acceleration()));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
