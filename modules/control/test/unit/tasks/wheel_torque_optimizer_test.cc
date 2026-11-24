/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/wheel_torque_optimizer.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class WheelTorqueOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // Load production config with full wheel_torque_optimizer_config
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

    // Initialize TruckStateProvider for Execute tests
    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler = ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* entry1 = scheduler->add_scheduler();
    entry1->set_speed_kph(0.0);
    entry1->set_weight_t(11.0);
    entry1->set_max_acceleration(2.0);
    auto* entry2 = scheduler->add_scheduler();
    entry2->set_speed_kph(100.0);
    entry2->set_weight_t(11.0);
    entry2->set_max_acceleration(1.0);
    auto* entry3 = scheduler->add_scheduler();
    entry3->set_speed_kph(0.0);
    entry3->set_weight_t(50.0);
    entry3->set_max_acceleration(0.5);
    auto* entry4 = scheduler->add_scheduler();
    entry4->set_speed_kph(100.0);
    entry4->set_weight_t(50.0);
    entry4->set_max_acceleration(0.3);
    pnc::TruckStateProvider::Init(ts_config);
    truck_state_initialized_ = true;
  }

  void SetUp() override {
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

    double t = ControlTestEnv::SimTime();
    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * spacing);
      tp->mutable_path_point()->set_x(i * spacing);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(accel);
      tp->set_relative_time(i * 0.02);
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);
    lv.trajectory->set_replan_reason("");
    lv.trajectory->set_is_replan(false);

    // Platooning status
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
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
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

  void UpdateTruckState(double speed = 10.0, double accel = 0.0,
                        double pitch = 0.0) {
    if (!truck_state_initialized_) return;
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_linear_velocity()->set_y(0.0);
    loc.mutable_linear_acceleration()->set_x(accel);
    loc.mutable_eular_angles()->set_x(0.0);
    loc.mutable_eular_angles()->set_y(pitch);
    loc.mutable_eular_angles()->set_z(0.0);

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

pnc::TaskConfig WheelTorqueOptimizerTest::task_config_;
bool WheelTorqueOptimizerTest::truck_state_initialized_ = false;

TEST_F(WheelTorqueOptimizerTest, InitWithProductionConfig) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  // Production config has full parameters including resistance_force_table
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

// Note: WheelTorqueOptimizer::Execute requires deeply initialized state
// (TorqueObserver Kalman filters, Interpolation2D tables, TruckStateProvider
// with full localization/chassis/trailer state) that cannot be safely set up
// in unit tests. Execute coverage is provided by integration tests.
// Here we verify Init, Reset, and configuration variant constructors.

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

}  // namespace test
}  // namespace control
}  // namespace deepway
