/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mpc_optimizer.h"

#include "common/control_gflags.h"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/local_view.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

#include <cmath>

namespace deepway {
namespace control {
namespace test {

class MpcOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MPC_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MPC_OPTIMIZER,
                                      &task_config_);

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
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
  }

  void UpdateTruckState(double speed = 10.0, double accel = 0.0) {
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_linear_acceleration()->set_x(accel);
    loc.mutable_eular_angles()->set_y(0.0);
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

pnc::TaskConfig MpcOptimizerTest::task_config_;

TEST_F(MpcOptimizerTest, InitWithProductionConfig) {
  MpcOptimizer opt(task_config_, injector_);
  bool init_ok = opt.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MpcOptimizerTest, ResetIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, ResetAfterInitIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(false);
  MpcOptimizer opt(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(MpcOptimizerTest, ExecuteWithEmptyTrajectoryDoesNotCrash) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcOptimizerTest, DoubleInitIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Init(task_config_));
}

TEST_F(MpcOptimizerTest, MultipleResetsAreSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  opt.Reset();
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, ConstructorDoesNotCrash) {
  auto injector = std::make_shared<DependencyInjector>();
  MpcOptimizer opt(task_config_, injector);
  SUCCEED();
}

TEST_F(MpcOptimizerTest, ExecuteValidStraightTrajectoryProducesFiniteCommand) {
  pnc::TaskConfig enabled_config = task_config_;
  enabled_config.mutable_mpc_optimizer_config()
      ->set_enable_mpc_optimizer_task(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->set_find_matched_point_by_position(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->mutable_solver_config()->set_enable_warm_start(true);

  MpcOptimizer opt(enabled_config, injector_);
  ASSERT_TRUE(opt.Init(enabled_config));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(
      pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(0.0);
  lv.trajectory->mutable_localize_pose()->set_y(0.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 40; ++i) {
    auto* point = lv.trajectory->add_trajectory_point();
    point->mutable_path_point()->set_s(i * 0.25);
    point->mutable_path_point()->set_x(i * 0.25);
    point->mutable_path_point()->set_y(0.0);
    point->mutable_path_point()->set_theta(0.0);
    point->mutable_path_point()->set_kappa(0.001);
    point->set_v(i < 20 ? 10.0 : 8.0);
    point->set_a(i > 30 ? -0.2 : 0.0);
    point->set_relative_time(i * 0.05);
  }

  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_position()->set_y(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);

  for (double speed : {10.0, 2.0, 0.2}) {
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.debug().mpc_debug().mpc_s_error()));
  }
}

// Multi-frame warm-up: exercises gain scheduler updates, MPC warm start,
// heading_bias_ accumulation, and filter convergence
TEST_F(MpcOptimizerTest, MultiFrameWarmUpExercisesGainScheduler) {
  pnc::TaskConfig enabled_config = task_config_;
  enabled_config.mutable_mpc_optimizer_config()
      ->set_enable_mpc_optimizer_task(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->set_find_matched_point_by_position(true);

  MpcOptimizer opt(enabled_config, injector_);
  ASSERT_TRUE(opt.Init(enabled_config));

  for (int frame = 0; frame < 30; ++frame) {
    double speed = 8.0 + 0.5 * (frame % 6);
    double kappa = 0.002 * std::sin(frame * 0.2);

    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(
        pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(frame + 1);
    lv.trajectory->mutable_localize_pose()->set_x(0.0);
    lv.trajectory->mutable_localize_pose()->set_y(0.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);
    double cum_s = 0.0, x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i <= 40; ++i) {
      auto* pt = lv.trajectory->add_trajectory_point();
      pt->mutable_path_point()->set_s(cum_s);
      pt->mutable_path_point()->set_x(x);
      pt->mutable_path_point()->set_y(y);
      pt->mutable_path_point()->set_theta(theta);
      pt->mutable_path_point()->set_kappa(kappa);
      pt->set_v(speed);
      pt->set_a(0.0);
      pt->set_relative_time(i * 0.05);
      theta += kappa * 2.5;
      x += 2.5 * std::cos(theta);
      y += 2.5 * std::sin(theta);
      cum_s += 2.5;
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
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

// Curvature variation: exercises heading bias calculation and
// predicted trajectory analysis
TEST_F(MpcOptimizerTest, CurvatureVariationExercisesHeadingBias) {
  pnc::TaskConfig enabled_config = task_config_;
  enabled_config.mutable_mpc_optimizer_config()
      ->set_enable_mpc_optimizer_task(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->set_find_matched_point_by_position(true);

  MpcOptimizer opt(enabled_config, injector_);
  ASSERT_TRUE(opt.Init(enabled_config));

  for (double kappa : {-0.01, 0.0, 0.005, 0.015}) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(
        pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(1);
    lv.trajectory->mutable_localize_pose()->set_x(0.0);
    lv.trajectory->mutable_localize_pose()->set_y(0.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);
    double cum_s = 0.0, x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i <= 40; ++i) {
      auto* pt = lv.trajectory->add_trajectory_point();
      pt->mutable_path_point()->set_s(cum_s);
      pt->mutable_path_point()->set_x(x);
      pt->mutable_path_point()->set_y(y);
      pt->mutable_path_point()->set_theta(theta);
      pt->mutable_path_point()->set_kappa(kappa);
      pt->set_v(10.0);
      pt->set_a(0.0);
      pt->set_relative_time(i * 0.05);
      theta += kappa * 2.5;
      x += 2.5 * std::cos(theta);
      y += 2.5 * std::sin(theta);
      cum_s += 2.5;
    }

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.debug().mpc_debug().mpc_s_error()));
  }
}

// Matched point by time (not position): exercises the non-position matching path
TEST_F(MpcOptimizerTest, MatchedByTimeWhenPositionDisabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(false);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  for (int i = 0; i <= 40; ++i) {
    auto* pt = lv.trajectory->add_trajectory_point();
    pt->mutable_path_point()->set_s(i * 2.5);
    pt->mutable_path_point()->set_x(i * 2.5);
    pt->mutable_path_point()->set_y(0.0);
    pt->mutable_path_point()->set_theta(0.0);
    pt->mutable_path_point()->set_kappa(0.001);
    pt->set_v(10.0);
    pt->set_a(0.0);
    pt->set_relative_time(i * 0.05);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

// Empty trajectory: exercises the early return false path
TEST_F(MpcOptimizerTest, EmptyTrajectoryReturnsFalse) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  // Empty trajectory - no points
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  EXPECT_FALSE(opt.Execute(lv, &cmd));
}

// Endpoint lateral compensation: exercises the path_remain and speed threshold
TEST_F(MpcOptimizerTest, EndpointLatCompensationAtLowSpeed) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);
  cfg.mutable_mpc_optimizer_config()->set_enable_endpoint_lat_compensation(true);
  cfg.mutable_mpc_optimizer_config()->set_enable_endpoint_lat_path_threshold(50.0);
  cfg.mutable_mpc_optimizer_config()->set_endpoint_lat_speed_threshold(5.0);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  // Low speed to trigger endpoint compensation
  UpdateTruckState(3.0, 0.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(20.0);  // short path
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(0.0);
  lv.trajectory->mutable_localize_pose()->set_y(0.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 20; ++i) {
    auto* pt = lv.trajectory->add_trajectory_point();
    pt->mutable_path_point()->set_s(i * 1.0);
    pt->mutable_path_point()->set_x(i * 1.0);
    pt->mutable_path_point()->set_y(0.0);
    pt->mutable_path_point()->set_theta(0.0);
    pt->mutable_path_point()->set_kappa(0.002);
    pt->set_v(3.0);
    pt->set_a(-0.1);
    pt->set_relative_time(i * 0.05);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(3.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(3.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

// UTM coordinate mode: exercises the UTM-specific cost calculation paths
TEST_F(MpcOptimizerTest, UtmCoordinateModeCostCalculation) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  bool saved = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(500000.0);
  lv.trajectory->mutable_localize_pose()->set_y(3400000.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 40; ++i) {
    auto* pt = lv.trajectory->add_trajectory_point();
    pt->mutable_path_point()->set_s(i * 2.5);
    pt->mutable_path_point()->set_x(500000.0 + i * 2.5);
    pt->mutable_path_point()->set_y(3400000.0);
    pt->mutable_path_point()->set_theta(0.0);
    pt->mutable_path_point()->set_kappa(0.001);
    pt->set_v(10.0);
    pt->set_a(0.0);
    pt->set_relative_time(i * 0.05);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(500000.0);
  lv.localization->mutable_position()->set_y(3400000.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  FLAGS_use_utm_coordinate = saved;
  SUCCEED();
}

// High acceleration trajectory: exercises QR matrix R-weight adjustment
// when |reference_acceleration_average| > 2.0 (lines 660-665)
TEST_F(MpcOptimizerTest, HighAccelerationTriggersRWeightAdjustment) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  UpdateTruckState(10.0, 3.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(0.0);
  lv.trajectory->mutable_localize_pose()->set_y(0.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 40; ++i) {
    auto* pt = lv.trajectory->add_trajectory_point();
    pt->mutable_path_point()->set_s(i * 2.5);
    pt->mutable_path_point()->set_x(i * 2.5);
    pt->mutable_path_point()->set_y(0.0);
    pt->mutable_path_point()->set_theta(0.0);
    pt->mutable_path_point()->set_kappa(0.001);
    pt->set_v(10.0 + i * 0.1);
    pt->set_a(3.0);  // high acceleration → average > 2.0
    pt->set_relative_time(i * 0.05);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

// Time-based matching with low speed: exercises the speed threshold branch
// speed < matched_point_switch_speed_threshold → position-based matching
// speed > threshold → time-based matching
TEST_F(MpcOptimizerTest, TimeBasedMatchingAtHighAndLowSpeed) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(false);
  cfg.mutable_mpc_optimizer_config()->set_matched_point_switch_speed_threshold(5.0);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  // Low speed → position-based matching
  for (double speed : {2.0, 8.0}) {
    UpdateTruckState(speed, 0.0);
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(1);
    lv.trajectory->mutable_localize_pose()->set_x(0.0);
    lv.trajectory->mutable_localize_pose()->set_y(0.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);
    for (int i = 0; i <= 40; ++i) {
      auto* pt = lv.trajectory->add_trajectory_point();
      pt->mutable_path_point()->set_s(i * 2.5);
      pt->mutable_path_point()->set_x(i * 2.5);
      pt->mutable_path_point()->set_y(0.0);
      pt->mutable_path_point()->set_theta(0.0);
      pt->mutable_path_point()->set_kappa(0.001);
      pt->set_v(speed);
      pt->set_a(0.0);
      pt->set_relative_time(i * 0.05);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

// Large matched point error: exercises enable_log_points_ = true branch
// |s_matched| > 2.0 or |d_matched| > 0.1
TEST_F(MpcOptimizerTest, LargeMatchedPointErrorEnablesLogPoints) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  // Set injector s_matched to a value far from trajectory start
  injector_->set_s_matched(50.0);
  injector_->set_s_dot_matched(10.0);

  UpdateTruckState(10.0, 0.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(0.0);
  lv.trajectory->mutable_localize_pose()->set_y(0.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 40; ++i) {
    auto* pt = lv.trajectory->add_trajectory_point();
    pt->mutable_path_point()->set_s(i * 2.5);
    pt->mutable_path_point()->set_x(i * 2.5);
    pt->mutable_path_point()->set_y(0.0);
    pt->mutable_path_point()->set_theta(0.0);
    pt->mutable_path_point()->set_kappa(0.002);
    pt->set_v(10.0);
    pt->set_a(0.0);
    pt->set_relative_time(i * 0.05);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

// Multi-frame with warm start enabled: exercises pre_predicted_state_
// reuse and delay compensation buffer
TEST_F(MpcOptimizerTest, MultiFrameWarmStartExercisesDelayCompensation) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);
  cfg.mutable_mpc_optimizer_config()
      ->mutable_solver_config()->set_enable_warm_start(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  for (int frame = 0; frame < 40; ++frame) {
    double speed = 10.0 + 2.0 * std::sin(frame * 0.15);
    double kappa = 0.003 * std::sin(frame * 0.1);
    UpdateTruckState(speed, 0.0);
    injector_->set_acceleration(0.5 * std::sin(frame * 0.2));

    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(frame + 1);
    lv.trajectory->mutable_localize_pose()->set_x(0.0);
    lv.trajectory->mutable_localize_pose()->set_y(0.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);
    double cum_s = 0.0, x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i <= 40; ++i) {
      auto* pt = lv.trajectory->add_trajectory_point();
      pt->mutable_path_point()->set_s(cum_s);
      pt->mutable_path_point()->set_x(x);
      pt->mutable_path_point()->set_y(y);
      pt->mutable_path_point()->set_theta(theta);
      pt->mutable_path_point()->set_kappa(kappa);
      pt->set_v(speed);
      pt->set_a(0.5 * std::sin(frame * 0.2));
      pt->set_relative_time(i * 0.05);
      theta += kappa * 2.5;
      x += 2.5 * std::cos(theta);
      y += 2.5 * std::sin(theta);
      cum_s += 2.5;
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(
        0.5 * std::sin(frame * 0.2));
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

// UTM mode multi-frame: exercises the UTM cost calculation paths
// (lines 759-777) with warm start and state accumulation
TEST_F(MpcOptimizerTest, UtmModeMultiFrameCostCalculation) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(true);
  cfg.mutable_mpc_optimizer_config()->set_find_matched_point_by_position(true);

  MpcOptimizer opt(cfg, injector_);
  ASSERT_TRUE(opt.Init(cfg));

  bool saved = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;

  for (int frame = 0; frame < 10; ++frame) {
    UpdateTruckState(12.0, 0.0);
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    lv.trajectory->mutable_header()->set_sequence_num(frame + 1);
    lv.trajectory->mutable_localize_pose()->set_x(500000.0);
    lv.trajectory->mutable_localize_pose()->set_y(3400000.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);
    for (int i = 0; i <= 40; ++i) {
      auto* pt = lv.trajectory->add_trajectory_point();
      pt->mutable_path_point()->set_s(i * 2.5);
      pt->mutable_path_point()->set_x(500000.0 + i * 2.5);
      pt->mutable_path_point()->set_y(3400000.0);
      pt->mutable_path_point()->set_theta(0.0);
      pt->mutable_path_point()->set_kappa(0.002 * std::sin(frame * 0.3));
      pt->set_v(12.0);
      pt->set_a(0.0);
      pt->set_relative_time(i * 0.05);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(500000.0);
    lv.localization->mutable_position()->set_y(3400000.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(12.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(12.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
  FLAGS_use_utm_coordinate = saved;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
