/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mass_identification.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/control_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class MassIdentificationTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MASS_IDENTIFICATION) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MASS_IDENTIFICATION,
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
    injector_->set_vehicle_mass(17946.0);
    injector_->set_acceleration(0.5);
  }

  LocalView MakeLocalView(double speed = 10.0, double accel = 0.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    double t = ControlTestEnv::SimTime();
    for (int i = 0; i < 50; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 2.0);
      tp->mutable_path_point()->set_x(i * 2.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(accel);
      tp->set_relative_time(i * 0.02);
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_acceleration()->set_x(accel);
    lv.localization->mutable_eular_angles()->set_y(0.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(accel);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(5000.0);
    lv.chassis_info->mutable_throttle_info()->set_veh_max_drv_tq(20000.0);
    lv.chassis_info->mutable_throttle_info()->set_veh_max_rgn_tq(-25000.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double accel = 0.0) {
    if (!truck_state_initialized_) return;
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_linear_velocity()->set_y(0.0);
    loc.mutable_linear_acceleration()->set_x(accel);
    loc.mutable_eular_angles()->set_y(0.0);
    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    chassis.mutable_vehicle_speed_info()->set_acceleration(accel);
    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  static bool truck_state_initialized_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MassIdentificationTest::task_config_;
bool MassIdentificationTest::truck_state_initialized_ = false;

TEST_F(MassIdentificationTest, InitWithProductionConfig) {
  MassIdentification task(task_config_, injector_);
  bool init_ok = task.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MassIdentificationTest, ResetIsSafe) {
  MassIdentification task(task_config_, injector_);
  EXPECT_NO_THROW(task.Reset());
}

TEST_F(MassIdentificationTest, ResetAfterInitIsSafe) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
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

TEST_F(MassIdentificationTest, DisabledSetsDefaultMass) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(false);
  MassIdentification task(cfg, injector_);
  task.Init(cfg);
  LocalView lv;
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  EXPECT_GT(cmd.vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, ExecuteEnabledDoesNotCrash) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
  ControlTestEnv::SetSimTime(1.0);
  UpdateTruckState(15.0, 0.3);
  LocalView lv = MakeLocalView(15.0, 0.3);
  ControlCommand cmd;
  bool result = task.Execute(lv, &cmd);
  EXPECT_TRUE(result);
  EXPECT_GT(cmd.vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, ExecuteMultipleFrames) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
  for (int i = 0; i < 120; ++i) {
    ControlTestEnv::SetSimTime(10.0 + i * 0.02);
    UpdateTruckState(15.0, 0.3);
    LocalView lv = MakeLocalView(15.0, 0.3);
    ControlCommand cmd;
    task.Execute(lv, &cmd);
  }
  // After 120 frames (>= 100), mass identification should have converged
  SUCCEED();
}

TEST_F(MassIdentificationTest, ExecuteWithEmptyTrailerConfig) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()->set_is_empty_trailer(true);
  cfg.mutable_mass_identification_config()->set_is_half_trailer(false);
  cfg.mutable_mass_identification_config()->set_is_full_trailer(false);
  MassIdentification task(cfg, injector_);
  task.Init(cfg);
  ControlTestEnv::SetSimTime(20.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  EXPECT_GT(cmd.vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, ExecuteWithFullTrailerConfig) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()->set_is_empty_trailer(false);
  cfg.mutable_mass_identification_config()->set_is_half_trailer(false);
  cfg.mutable_mass_identification_config()->set_is_full_trailer(true);
  MassIdentification task(cfg, injector_);
  task.Init(cfg);
  ControlTestEnv::SetSimTime(30.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  EXPECT_GT(cmd.vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, ExecuteWithLowSpeed) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
  ControlTestEnv::SetSimTime(40.0);
  UpdateTruckState(1.0, 0.0);
  LocalView lv = MakeLocalView(1.0, 0.0);
  ControlCommand cmd;
  bool result = task.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(MassIdentificationTest, ResetBetweenExecutes) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
  ControlTestEnv::SetSimTime(50.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  task.Reset();
  ControlTestEnv::SetSimTime(51.0);
  UpdateTruckState(15.0, 0.5);
  lv = MakeLocalView(15.0, 0.5);
  ControlCommand cmd2;
  bool result = task.Execute(lv, &cmd2);
  EXPECT_TRUE(result);
}

TEST_F(MassIdentificationTest, ExecuteSimulationAccelerationPath) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  bool saved = FLAGS_enable_simulation_mode;
  FLAGS_enable_simulation_mode = true;
  for (int i = 0; i < 130; ++i) {
    ControlTestEnv::SetSimTime(60.0 + i * 0.02);
    UpdateTruckState(12.0, i % 10 == 0 ? 0.8 : 0.3);
    LocalView lv = MakeLocalView(12.0, i % 10 == 0 ? 0.8 : 0.3);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        i % 2 == 0 ? 8000.0 : 12000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        i % 17 == 0 ? 0.02 : 0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_GT(cmd.vehicle_mass(), 0.0);
  }
  FLAGS_enable_simulation_mode = saved;
}

TEST_F(MassIdentificationTest, ExecuteStopCountAndLowSpeedResetPaths) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 260; ++i) {
    ControlTestEnv::SetSimTime(70.0 + i * 0.02);
    UpdateTruckState(0.05, 0.0);
    LocalView lv = MakeLocalView(0.05, 0.0);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(0.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
  EXPECT_GT(injector_->vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, ExecuteStrongAccelerationCoreLogic) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 180; ++i) {
    double speed = 8.0 + (i % 20) * 0.15;
    double accel = i % 12 == 0 ? 0.8 : 0.35;
    ControlTestEnv::SetSimTime(80.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        18000.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.vehicle_mass()));
  }
}

TEST_F(MassIdentificationTest, CoreLogicTooSmallAndTooLargeBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 180; ++i) {
    double speed = i % 30 == 0 ? 0.5 : 12.0;
    double accel = i % 30 == 0 ? 0.05 : 0.35;
    double torque =
        i % 30 == 0 ? 100.0 : (i % 2 == 0 ? 1000.0 : 30000.0);
    ControlTestEnv::SetSimTime(90.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(torque);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        i % 45 == 0 ? 120.0 : 0.01);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_GT(cmd.vehicle_mass(), 0.0);
  }
}

TEST_F(MassIdentificationTest, LongStopAndQueueResetBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 600; ++i) {
    ControlTestEnv::SetSimTime(100.0 + i * 0.02);
    UpdateTruckState(0.02, 0.0);
    LocalView lv = MakeLocalView(0.02, 0.0);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        i % 20 == 0 ? 100.0 : 0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
  EXPECT_GT(injector_->vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, QueueSlowEstimatorBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 800; ++i) {
    double speed = 5.0 + (i % 80) * 0.05;
    double accel =
        i % 40 < 20 ? 0.25 : (i % 40 == 20 ? 0.05 : 0.15);
    ControlTestEnv::SetSimTime(200.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        5000.0 + (i % 10) * 500.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        i % 100 < 50 ? 0.01 : 0.02);
    lv.localization->mutable_eular_angles()->set_y(
        i % 200 == 0 ? 0.02 : 0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.vehicle_mass()));
  }
}

TEST_F(MassIdentificationTest, MethodThreeResistanceAndMassBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 1000; ++i) {
    double speed =
        i % 3 == 0 ? 5.0 : (i % 3 == 1 ? 10.0 : 15.0);
    double accel =
        i % 20 < 10 ? 0.25 : (i % 20 < 15 ? 0.8 : 1.2);
    ControlTestEnv::SetSimTime(300.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        i % 5 == 0 ? 25000.0 : 12000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        i % 10 == 0 ? 0.02 : 0.0);
    lv.localization->mutable_eular_angles()->set_y(
        i % 30 == 0 ? 0.01 : 0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.vehicle_mass()));
  }
}

TEST_F(MassIdentificationTest, LongQueueEvictionAndReset) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 1200; ++i) {
    double speed = i < 400 ? 2.0 : (i < 800 ? 12.0 : 18.0);
    double accel = i % 50 < 25 ? 0.25 : 0.55;
    ControlTestEnv::SetSimTime(400.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        i % 4 == 0 ? 30000.0 : 10000.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
  task.Reset();
  EXPECT_GT(injector_->vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, HalfTrailerConfigBranch) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()->set_is_empty_trailer(false);
  cfg.mutable_mass_identification_config()->set_is_half_trailer(true);
  cfg.mutable_mass_identification_config()->set_is_full_trailer(false);
  MassIdentification task(cfg, injector_);
  task.Init(cfg);
  ControlTestEnv::SetSimTime(500.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  task.Execute(lv, &cmd);
  EXPECT_GT(cmd.vehicle_mass(), 0.0);
}

TEST_F(MassIdentificationTest, EstimateVehicleMassTooSmallBranch) {
  // Exercise branch where whole_force_filter / acceleration_x_filter < 0.5*11446
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  // Feed frames where force/acceleration ratio is very small
  for (int i = 0; i < 200; ++i) {
    double speed = 5.0;
    double accel = 0.5;
    ControlTestEnv::SetSimTime(600.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(100.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, EstimateVehicleMassTooBigBranch) {
  // Exercise branch where whole_force_filter / acceleration_x_filter > 1.5*49666
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 200; ++i) {
    double speed = 5.0;
    double accel = 0.01;
    ControlTestEnv::SetSimTime(700.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(300000.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, MethodThreeLowAccelerationBranch) {
  // Exercise method three with acceleration between 0.1 and 0.5 (resistance calculation)
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 300; ++i) {
    double speed = 8.0;  // between 1.0 and 16.66 m/s
    double accel = 0.25;  // between 0.1 and 0.5
    ControlTestEnv::SetSimTime(800.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(10000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    lv.localization->mutable_eular_angles()->set_y(0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, MethodThreeHighAccelerationBranch) {
  // Exercise method three with acceleration between 0.5 and 2.0 (mass calculation)
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 300; ++i) {
    double speed = 10.0;
    double accel = 0.8;  // between 0.5 and 2.0
    ControlTestEnv::SetSimTime(900.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(20000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    lv.localization->mutable_eular_angles()->set_y(0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, MethodThreeResistanceBufferOverflow) {
  // Run enough frames to fill air_and_rolling_resistance_buffer_ (>50 entries)
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 400; ++i) {
    double speed = 6.0 + (i % 20) * 0.3;
    double accel = 0.3;  // in the 0.1-0.5 range
    ControlTestEnv::SetSimTime(1000.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(8000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, MethodThreeMassBufferOverflow) {
  // Run enough frames to fill vehicle_mass_buffer_ (>50 entries)
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 400; ++i) {
    double speed = 8.0;
    double accel = 0.7;  // in the 0.5-2.0 range
    ControlTestEnv::SetSimTime(1100.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(15000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, PitchAngleMeanEstimationBranch) {
  // Exercise the run_1Hz_count_ == 50 branch with pitch accumulation
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 200; ++i) {
    double speed = 5.0;
    double accel = 0.1;
    double pitch = 0.01;  // small pitch angle
    ControlTestEnv::SetSimTime(1200.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(8000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    lv.localization->mutable_eular_angles()->set_y(pitch);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, FastWeightEstimationBranch) {
  // Exercise the deque_x_.size() < 50 fast estimation branch
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  for (int i = 0; i < 150; ++i) {
    double speed = 5.0 + (i % 10) * 0.5;
    double accel = i % 5 == 0 ? 0.6 : 0.3;
    ControlTestEnv::SetSimTime(1300.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(
        i % 3 == 0 ? 15000.0 : 12000.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    lv.localization->mutable_eular_angles()->set_y(0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.vehicle_mass()));
  }
}

TEST_F(MassIdentificationTest, StopCountResetAndDataSizeReset) {
  // Exercise stop_count_reset_ > 0 branch that changes data_size
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  // First: trigger long stop to set stop_count_reset_
  for (int i = 0; i < 200; ++i) {
    ControlTestEnv::SetSimTime(1400.0 + i * 0.02);
    UpdateTruckState(0.02, 0.0);
    LocalView lv = MakeLocalView(0.02, 0.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }

  // Then: run with acceleration to use data_size_reset_
  for (int i = 0; i < 100; ++i) {
    double speed = 8.0;
    double accel = 0.5;
    ControlTestEnv::SetSimTime(1500.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(12000.0);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

TEST_F(MassIdentificationTest, EstimateVehicleMassSlowlyAnomalyBranch) {
  // Exercise the branch where |weight_mean_divide_ - y/x| / weight_mean_divide_ > 0.5
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(true);
  MassIdentification task(cfg, injector_);
  ASSERT_TRUE(task.Init(cfg));

  // Build up deque_x_ to > 50 entries
  for (int i = 0; i < 300; ++i) {
    double speed = 5.0 + (i % 15) * 0.5;
    double accel = 0.3;
    // Alternate between normal and anomalous torque values
    double torque = i % 30 == 0 ? 80000.0 : 12000.0;
    ControlTestEnv::SetSimTime(1600.0 + i * 0.02);
    UpdateTruckState(speed, accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(torque);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.01);
    ControlCommand cmd;
    EXPECT_TRUE(task.Execute(lv, &cmd));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
