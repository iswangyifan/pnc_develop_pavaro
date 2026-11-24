/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/wheel_torque_optimizer.h"

#include <cmath>

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/control_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "control_config.pb.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class WheelTorqueOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::WHEEL_TORQUE_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER,
                                      &task_config_);
  }

  void SetUp() override {
    // Initialize TruckStateProvider from production config every test
    // This provides complete truck state config (Kalman covariances,
    // acceleration scheduler, etc.) that prevents SEGFAULT in Execute.
    ControlConfig control_config;
    pnc::File::GetProtoConfig(
        ControlTestEnv::ConfigPath("control/control.pb.txt"), &control_config);
    pnc::TruckStateProvider::Init(control_config.truck_state_config());

    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_vehicle_mass(17946.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
  }

  LocalView MakeLocalView(double speed = 10.0, double accel = 0.0,
                          int num_points = 50, double spacing = 2.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(num_points * spacing);
    lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(1);
    lv.trajectory->set_replan_reason("");
    lv.trajectory->set_is_replan(false);

    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * spacing);
      tp->mutable_path_point()->set_x(i * spacing);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(accel);
      tp->set_relative_time(i * 0.05);
    }

    auto* platoon = lv.trajectory->mutable_platooning_status();
    auto* join = platoon->mutable_join_platoon_status();
    join->set_speed_difference(0.0);
    join->set_front_bumper_distance(20.0);

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_velocity()->set_y(0.0);
    lv.localization->mutable_linear_acceleration()->set_x(accel);

    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(accel);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(false);
    lv.chassis_info->mutable_vehicle_body_info()->set_hnp_work_status(
        pnc::HNPStatus::HNP_CONTROL);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(0.0);
    lv.chassis_info->mutable_throttle_info()->set_veh_max_drv_tq(20000.0);
    lv.chassis_info->mutable_throttle_info()->set_veh_max_rgn_tq(-25000.0);
    lv.chassis_info->mutable_brake_info()->set_epb_status(pnc::BrakeInfo::RELEASED);

    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double accel = 0.0) {
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_linear_velocity()->set_y(0.0);
    loc.mutable_linear_acceleration()->set_x(accel);
    loc.mutable_eular_angles()->set_x(0.0);
    loc.mutable_eular_angles()->set_y(0.0);
    loc.mutable_eular_angles()->set_z(0.0);

    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed);
    chassis.mutable_vehicle_speed_info()->set_acceleration(accel);

    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig WheelTorqueOptimizerTest::task_config_;

// ========== Init / Reset / Constructor Tests ==========

TEST_F(WheelTorqueOptimizerTest, InitWithProductionConfig) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  bool init_ok = opt.Init(task_config_);
  EXPECT_TRUE(init_ok);
}

TEST_F(WheelTorqueOptimizerTest, ResetIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, ResetAfterInitIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, DoubleInitIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Init(task_config_));
}

TEST_F(WheelTorqueOptimizerTest, ConstructorWithInjector) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  SUCCEED();
}

// ========== Execute Tests (from test_zk, proven to work) ==========

TEST_F(WheelTorqueOptimizerTest, NormalAndUrgentDecelerationBranches) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  injector_->set_acceleration(0.5);
  for (const auto& pair : {std::pair<double, double>{10.0, 0.0},
                           std::pair<double, double>{8.0, -3.0},
                           std::pair<double, double>{0.2, -0.1}}) {
    auto lv = MakeLocalView(pair.first, pair.second);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    injector_->set_acceleration(pair.second);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

TEST_F(WheelTorqueOptimizerTest, EpbApplyAndReleaseTransitions) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
      pnc::EpbRequest::APPLY);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  for (int i = 0; i < 20; ++i) {
    auto* point = lv.trajectory->add_trajectory_point();
    point->mutable_path_point()->set_s(i * 5.0);
    point->mutable_path_point()->set_x(i * 5.0);
    point->set_v(1.0);
    point->set_a(-0.2);
    point->set_relative_time(i * 0.1);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_linear_velocity()->set_x(1.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(1.0);
  lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(-0.2);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_brake_info()->set_epb_status(pnc::BrakeInfo::APPLIED);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);

  injector_->set_acceleration(-0.5);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_EQ(cmd.vehicle_body_control().epb_request(), pnc::EpbRequest::APPLY);

  lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
      pnc::EpbRequest::RELEASE);
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(std::isfinite(cmd.acceleration()));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteCruiseScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(15.0, 0.0);
  LocalView lv = MakeLocalView(15.0, 0.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(std::isfinite(cmd.wheel_torque()));
  EXPECT_TRUE(std::isfinite(cmd.decelerate()));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteAccelerationScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(10.0, 0.5);
  injector_->set_acceleration(0.5);
  LocalView lv = MakeLocalView(10.0, 0.5);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteDecelerationScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(15.0, -1.0);
  injector_->set_acceleration(-1.0);
  LocalView lv = MakeLocalView(15.0, -1.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteEmergencyBrakeScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(20.0, -3.0);
  injector_->set_acceleration(-3.0);
  LocalView lv = MakeLocalView(20.0, -3.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteLowSpeedScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(0.5, 0.0);
  injector_->set_acceleration(0.0);
  LocalView lv = MakeLocalView(0.5, 0.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteStopScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(0.1, -0.5);
  injector_->set_acceleration(-0.5);
  LocalView lv = MakeLocalView(0.1, -0.5, 50, 2.0);
  lv.trajectory->mutable_trajectory_point(49)->set_v(0.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteMultipleFramesConsecutively) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  for (int i = 0; i < 20; ++i) {
    double speed = 10.0 + i * 0.1;
    UpdateTruckState(speed, 0.1);
    injector_->set_acceleration(0.1);
    LocalView lv = MakeLocalView(speed, 0.1);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ExecuteWithPlatoonScenario) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(15.0, -0.5);
  injector_->set_acceleration(-0.5);
  LocalView lv = MakeLocalView(15.0, -0.5);
  lv.trajectory->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::PLATOON);
  lv.trajectory->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_front_bumper_distance(3.0);
  lv.trajectory->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_speed_difference(-3.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteWithFullLoadMass) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  injector_->set_vehicle_mass(40000.0);
  UpdateTruckState(10.0, 0.0);
  injector_->set_acceleration(0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ExecuteWithEmptyLoadMass) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  injector_->set_vehicle_mass(13000.0);
  UpdateTruckState(15.0, 0.0);
  injector_->set_acceleration(0.0);
  LocalView lv = MakeLocalView(15.0, 0.0);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(WheelTorqueOptimizerTest, ResetClearsState) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  UpdateTruckState(10.0, 0.0);
  injector_->set_acceleration(0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);

  opt.Reset();

  UpdateTruckState(10.0, 0.0);
  LocalView lv2 = MakeLocalView(10.0, 0.0);
  ControlCommand cmd2;
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));
}

// ========== Config Variant Tests ==========

TEST_F(WheelTorqueOptimizerTest, InitWithSlopeCompensationConfig) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_wheel_torque_optimizer_config()->set_enable_slope_compensation(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  EXPECT_TRUE(opt.Init(cfg));
}

TEST_F(WheelTorqueOptimizerTest, InitWithNegativeTorqueDecConfig) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_wheel_torque_optimizer_config()->set_enable_negative_torque_dec(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  EXPECT_TRUE(opt.Init(cfg));
}

TEST_F(WheelTorqueOptimizerTest, InitWithAllFiltersEnabled) {
  pnc::TaskConfig cfg = task_config_;
  auto* wto_cfg = cfg.mutable_wheel_torque_optimizer_config();
  wto_cfg->set_enable_wheel_torque_filter(true);
  wto_cfg->set_enable_acceleration_filter(true);
  wto_cfg->set_enable_acceleration_mean_filter(true);
  wto_cfg->set_enable_brake_filter(true);
  wto_cfg->set_enable_pitch_angle_filter(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  EXPECT_TRUE(opt.Init(cfg));
}

TEST_F(WheelTorqueOptimizerTest, ResetMultipleTimes) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  opt.Reset();
  opt.Reset();
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, BoschEbsAndClosedLoopFeedbackBranches) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  bool saved_bosch = FLAGS_ctrl_enable_bosch_simple_ebs_switch;
  bool saved_closed_loop = FLAGS_ctrl_enable_dec_closed_loop;
  FLAGS_ctrl_enable_bosch_simple_ebs_switch = true;
  FLAGS_ctrl_enable_dec_closed_loop = true;

  for (double speed : {0.2, 0.8, 1.2, 8.0}) {
    UpdateTruckState(speed, -0.8);
    injector_->set_acceleration(-0.8);
    LocalView lv = MakeLocalView(speed, -0.8);
    lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);
    lv.chassis_info->mutable_vehicle_body_info()
        ->set_kemi_or_bosch_ebs_config(true);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
  FLAGS_ctrl_enable_bosch_simple_ebs_switch = saved_bosch;
  FLAGS_ctrl_enable_dec_closed_loop = saved_closed_loop;
}

TEST_F(WheelTorqueOptimizerTest, TollGateStopPointValidBranches) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));
  bool saved = FLAGS_ctrl_enable_point_stop_logic;
  FLAGS_ctrl_enable_point_stop_logic = true;

  for (double distance : {5.0, 1.0, 0.2, -0.2}) {
    UpdateTruckState(1.0, -0.5);
    injector_->set_acceleration(-0.5);
    LocalView lv = MakeLocalView(1.0, -0.5);
    lv.trajectory->mutable_scenario_status()->set_scenario_type(
        pnc::ScenarioType::PLATOON_TOLL_GATE);
    lv.trajectory->set_min_stop_distance(distance);
    lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    for (int i = 0; i < 102; ++i) {
      ControlCommand cmd;
      EXPECT_TRUE(opt.Execute(lv, &cmd));
      EXPECT_TRUE(std::isfinite(cmd.acceleration()));
    }
  }
  FLAGS_ctrl_enable_point_stop_logic = saved;
}

TEST_F(WheelTorqueOptimizerTest, LaneBreakHoldAndReentryBranches) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  for (int i = 0; i < 120; ++i) {
    double speed = i < 30 ? 0.2 : 0.8;
    UpdateTruckState(speed, -1.0);
    injector_->set_acceleration(-1.0);
    LocalView lv = MakeLocalView(speed, -1.0);
    lv.trajectory->set_is_replan(i % 40 < 20);
    lv.trajectory->set_replan_reason(i % 40 < 20 ? "lane_break" : "");
    lv.trajectory->set_min_stop_distance(0.1);
    lv.chassis_info->mutable_vehicle_body_info()->set_hnp_work_status(
        pnc::HNPStatus::HNP_CONTROL);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

TEST_F(WheelTorqueOptimizerTest, NegativeTorqueCountingAndGearBranches) {
  pnc::TaskConfig cfg = task_config_;
  auto* config = cfg.mutable_wheel_torque_optimizer_config();
  config->set_enable_negative_torque_dec(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (double speed : {0.2, 1.0, 3.0, 8.0, 20.0}) {
    for (pnc::GearPosition gear :
         {pnc::GEAR_D, pnc::GEAR_N, pnc::GEAR_R}) {
      UpdateTruckState(speed, speed < 2.0 ? -0.5 : -2.0);
      injector_->set_acceleration(speed < 2.0 ? -0.5 : -2.0);
      LocalView lv = MakeLocalView(speed, speed < 2.0 ? -0.5 : -2.0);
      lv.chassis_info->mutable_gear_info()->set_gearbox_actual(gear);
      lv.chassis_info->mutable_throttle_info()->set_veh_max_rgn_tq(
          speed == 3.0 ? 0.0 : -25000.0);
      for (int i = 0; i < 12; ++i) {
        ControlCommand cmd;
        EXPECT_TRUE(opt.Execute(lv, &cmd));
        EXPECT_TRUE(std::isfinite(cmd.wheel_torque()));
        EXPECT_TRUE(std::isfinite(cmd.decelerate()));
      }
    }
  }
}

TEST_F(WheelTorqueOptimizerTest, SimulationAndAebTestModes) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_wheel_torque_optimizer_config()
      ->set_enable_negative_torque_dec(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  bool saved_sim = FLAGS_enable_simulation_mode;
  bool saved_aeb = FLAGS_ctrl_enable_aeb_test;
  FLAGS_enable_simulation_mode = true;
  FLAGS_ctrl_enable_aeb_test = true;

  for (int i = 0; i < 80; ++i) {
    double speed = i < 40 ? 12.0 : 0.5;
    double accel = i % 20 < 10 ? -2.5 : 0.5;
    UpdateTruckState(speed, accel);
    injector_->set_acceleration(accel);
    LocalView lv = MakeLocalView(speed, accel);
    lv.trajectory->set_is_replan(i % 25 == 0);
    lv.trajectory->set_replan_reason(i % 25 == 0 ? "lane_break" : "");
    lv.trajectory->set_brake_prefill_req(i % 12 == 0);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
  FLAGS_enable_simulation_mode = saved_sim;
  FLAGS_ctrl_enable_aeb_test = saved_aeb;
}

TEST_F(WheelTorqueOptimizerTest, FullStopEnterAndQuitBranches) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  for (int i = 0; i < 150; ++i) {
    double speed = i < 100 ? 0.05 : 2.0;
    UpdateTruckState(speed, i < 100 ? 0.0 : -1.0);
    injector_->set_acceleration(i < 100 ? 0.0 : -1.0);
    LocalView lv = MakeLocalView(speed, i < 100 ? 0.0 : -1.0);
    lv.trajectory->mutable_trajectory_point(
        lv.trajectory->trajectory_point_size() - 1)
        ->set_v(i < 100 ? 0.0 : 1.0);
    injector_->set_s_matched(
        lv.trajectory->trajectory_point(
              lv.trajectory->trajectory_point_size() - 1)
            .path_point()
            .s() -
        (i < 100 ? 0.0 : 5.0));
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
  }
}

TEST_F(WheelTorqueOptimizerTest, SlopeStopEpbFeedbackAndReleaseBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_wheel_torque_optimizer_config()
      ->set_enable_slope_compensation(true);
  cfg.mutable_wheel_torque_optimizer_config()
      ->set_enable_negative_torque_dec(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int i = 0; i < 4600; ++i) {
    double speed = i < 400 ? 0.2 : 0.8;
    UpdateTruckState(speed, i % 100 < 50 ? -1.0 : 0.2);
    injector_->set_acceleration(i % 100 < 50 ? -1.0 : 0.2);
    LocalView lv = MakeLocalView(speed, i % 100 < 50 ? -1.0 : 0.2);
    lv.trajectory->set_is_replan(i % 200 < 100);
    lv.trajectory->set_replan_reason(i % 200 < 100 ? "lane_break" : "");
    lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
        i % 300 < 240 ? pnc::EpbRequest::APPLY
                      : pnc::EpbRequest::RELEASE);
    lv.chassis_info->mutable_brake_info()->set_epb_status(
        i % 180 < 90 ? pnc::BrakeInfo::APPLIED
                     : pnc::BrakeInfo::RELEASED);
    lv.chassis_info->mutable_vehicle_body_info()
        ->set_hnp_work_status(pnc::HNPStatus::HNP_CONTROL);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(
        i % 300 < 200 ? pnc::GEAR_D : pnc::GEAR_N);
    lv.localization->mutable_eular_angles()->set_y(
        i % 2 == 0 ? 0.04 : -0.04);
    lv.trajectory->mutable_trajectory_point(
        lv.trajectory->trajectory_point_size() - 1)
        ->set_v(i % 100 < 50 ? 0.0 : 0.2);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.wheel_torque()));
  }
}

TEST_F(WheelTorqueOptimizerTest, LeaderStoppedAndSlopeCompensationBranches) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_wheel_torque_optimizer_config()
      ->set_enable_slope_compensation(true);
  cfg.mutable_wheel_torque_optimizer_config()
      ->set_enable_pitch_angle_filter(true);
  WheelTorqueOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (double bumper : {1.2, 3.0, 5.0, 6.5, 8.0}) {
    for (double speed_difference : {-4.0, -1.0, 0.0, 2.0}) {
      for (double pitch : {-0.04, 0.0, 0.04}) {
        UpdateTruckState(2.0, -1.0);
        injector_->set_acceleration(-1.0);
        LocalView lv = MakeLocalView(2.0, -1.0);
        lv.trajectory->mutable_scenario_status()->set_scenario_type(
            pnc::ScenarioType::LANE_FOLLOW);
        auto* join =
            lv.trajectory->mutable_platooning_status()
                ->mutable_join_platoon_status();
        join->set_front_bumper_distance(bumper);
        join->set_speed_difference(speed_difference);
        lv.localization->mutable_eular_angles()->set_y(pitch);
        lv.trajectory->mutable_trajectory_point(49)->set_a(-1.0);
        lv.trajectory->mutable_trajectory_point(49)->set_v(0.2);
        for (int i = 0; i < 12; ++i) {
          ControlCommand cmd;
          EXPECT_TRUE(opt.Execute(lv, &cmd));
          EXPECT_TRUE(std::isfinite(cmd.decelerate()));
        }
      }
    }
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
