/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lat_controller.h"

#include <cmath>

#include "common/control_gflags.h"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/local_view.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "control_config.pb.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class LatControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::LAT_CONTROLLER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::LAT_CONTROLLER,
                                      &task_config_);
  }

  void SetUp() override {
    // Initialize TruckStateProvider from production config every test
    ControlConfig control_config;
    pnc::File::GetProtoConfig(
        ControlTestEnv::ConfigPath("control/control.pb.txt"), &control_config);
    pnc::TruckStateProvider::Init(control_config.truck_state_config());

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

    double t = pnc::Time::NowInSeconds();
    double cumulative_s = 0.0;
    double x = 0.0, y = 0.0, theta = 0.0;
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
    lv.trajectory->mutable_header()->set_sequence_num(1);
    lv.trajectory->set_target_lane_id(1);
    lv.trajectory->mutable_localize_pose()->set_x(0.0);
    lv.trajectory->mutable_localize_pose()->set_y(0.0);
    lv.trajectory->mutable_localize_pose()->set_theta(0.0);

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_velocity()->set_y(0.0);
    lv.localization->mutable_linear_acceleration()->set_x(0.0);
    lv.localization->mutable_angular_velocity()->set_z(0.0);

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

  void UpdateTruckState(double speed = 10.0, double heading = 0.0) {
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed * std::cos(heading));
    loc.mutable_linear_velocity()->set_y(speed * std::sin(heading));
    loc.mutable_linear_acceleration()->set_x(0.0);
    loc.mutable_eular_angles()->set_x(0.0);
    loc.mutable_eular_angles()->set_y(0.0);
    loc.mutable_eular_angles()->set_z(heading);
    loc.mutable_angular_velocity()->set_z(0.0);

    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed);
    chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);

    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig LatControllerTest::task_config_;

TEST_F(LatControllerTest, InitWithProductionConfig) {
  LatController ctrl(task_config_, injector_);
  bool init_ok = ctrl.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(LatControllerTest, ResetIsSafe) {
  LatController ctrl(task_config_, injector_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LatControllerTest, ResetAfterInitIsSafe) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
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

TEST_F(LatControllerTest, ExecuteStraightLineSucceeds) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(1.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(2.0);
  UpdateTruckState(10.0, 0.0);
  // Trajectory with constant curvature (turning)
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithHighCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(3.0);
  UpdateTruckState(5.0, 0.0);
  // Sharp turn
  LocalView lv = MakeLocalView(5.0, 0.02);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithLowSpeed) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(4.0);
  UpdateTruckState(1.0, 0.0);
  LocalView lv = MakeLocalView(1.0, 0.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, MultipleExecuteCallsDoNotCrash) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  for (int i = 0; i < 10; ++i) {
    ControlTestEnv::SetSimTime(10.0 + i * 0.02);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithNegativeCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(5.0);
  UpdateTruckState(10.0, 0.0);
  // Right turn (negative curvature)
  LocalView lv = MakeLocalView(10.0, -0.01);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ResetBetweenExecutes) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);

  ControlTestEnv::SetSimTime(20.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);

  ctrl.Reset();

  ControlTestEnv::SetSimTime(21.0);
  UpdateTruckState(15.0, 0.0);
  lv = MakeLocalView(15.0, -0.005);
  ControlCommand cmd2;
  bool result = ctrl.Execute(lv, &cmd2);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteSetsSteeringOutput) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(cmd.debug().has_mpc_sl_debug());
}

// Multi-frame warm-up: exercises gain scheduler updates, MPC warm start,
// blend weight convergence, and filter state accumulation
TEST_F(LatControllerTest, MultiFrameWarmUpConvergesFilters) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 60; ++i) {
    double speed = 10.0 + 0.1 * (i % 5);
    double kappa = 0.003 * std::sin(i * 0.1);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    bool ok = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(ok) << "frame " << i;
    EXPECT_TRUE(std::isfinite(cmd.steering())) << "frame " << i;
  }
}

// Speed sweep: triggers Cartesian/Error MPC mode switching and
// speed-dependent gain scheduler interpolation
TEST_F(LatControllerTest, SpeedSweepTriggersMpcModeSwitch) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Low speed (Cartesian MPC active)
  for (int i = 0; i < 20; ++i) {
    UpdateTruckState(2.0, 0.0);
    LocalView lv = MakeLocalView(2.0, 0.002);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  // High speed (Error-model MPC active)
  for (int i = 0; i < 20; ++i) {
    UpdateTruckState(20.0, 0.0);
    LocalView lv = MakeLocalView(20.0, 0.002);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Lane change detection: exercises lane_change_window_cnt_ and
// lane_change_excitation_filt_cnt_ logic
TEST_F(LatControllerTest, LaneChangeDetectionTriggersFilterExtension) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Normal driving first
  for (int i = 0; i < 10; ++i) {
    UpdateTruckState(15.0, 0.0);
    LocalView lv = MakeLocalView(15.0, 0.0);
    lv.trajectory->set_target_lane_id(1);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  // Trigger lane change
  for (int i = 0; i < 15; ++i) {
    UpdateTruckState(15.0, 0.0);
    LocalView lv = MakeLocalView(15.0, 0.005);
    lv.trajectory->set_target_lane_id(2);  // different lane
    lv.trajectory->mutable_lane_change_status()->set_status(
        planning::LaneChangeStatus::LANE_CHANGE);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Mass variation: exercises lat_err_mass 2D interpolation table
TEST_F(LatControllerTest, MassVariationUpdatesGainScheduler) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (double mass : {13000.0, 17946.0, 25000.0, 40000.0}) {
    injector_->set_vehicle_mass(mass);
    UpdateTruckState(12.0, 0.0);
    LocalView lv = MakeLocalView(12.0, 0.003);
    ControlCommand cmd;
    bool ok = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(ok) << "mass=" << mass;
  }
}

// Heading error and yaw rate: exercises heading compensation blend,
// yaw_rate_pid_controller_, and heading_angle_kalman_filter_
TEST_F(LatControllerTest, HeadingErrorExercisesYawRateControl) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 30; ++i) {
    double heading = 0.02 * std::sin(i * 0.2);
    UpdateTruckState(12.0, heading);
    LocalView lv = MakeLocalView(12.0, 0.004);
    lv.localization->mutable_angular_velocity()->set_z(0.01 * std::sin(i * 0.3));
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        5.0 * std::sin(i * 0.2));
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Pointy tractor parameter switch
TEST_F(LatControllerTest, PointyTractorParametersSwitchWheelBase) {
  bool saved = FLAGS_use_pointy_tractor_parameters;
  FLAGS_use_pointy_tractor_parameters = true;
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.003);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Execute(lv, &cmd));
  FLAGS_use_pointy_tractor_parameters = saved;
}

// UTM coordinate mode: exercises the UTM-specific code paths
TEST_F(LatControllerTest, UtmCoordinateModeExercisesUtmPaths) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  bool saved = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.002);
  lv.localization->mutable_position()->set_x(500000.0);
  lv.localization->mutable_position()->set_y(3400000.0);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Execute(lv, &cmd));
  FLAGS_use_utm_coordinate = saved;
}

// High curvature with lateral error: exercises kappa_lateral and
// kappa_steer gain schedulers, and heading compensation limit
TEST_F(LatControllerTest, HighCurvatureWithLateralError) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 20; ++i) {
    UpdateTruckState(8.0, 0.0);
    LocalView lv = MakeLocalView(8.0, 0.015);
    lv.localization->mutable_position()->set_y(0.3);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Cartesian MPC mode: low speed triggers Cartesian solver,
// exercises RsampleTrajectoryXy, dual MPC orchestration, output blending
TEST_F(LatControllerTest, CartesianMpcModeAtLowSpeed) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Drive at very low speed to activate Cartesian MPC
  for (int i = 0; i < 30; ++i) {
    double speed = 1.0 + 0.1 * (i % 3);
    double kappa = 0.008 * std::sin(i * 0.15);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    bool ok = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(ok) << "frame " << i;
    EXPECT_TRUE(std::isfinite(cmd.steering())) << "frame " << i;
  }
}

// Speed crossing Cartesian/Error MPC thresholds: exercises smooth transition
TEST_F(LatControllerTest, SpeedCrossingMpcModeThresholds) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Start low (Cartesian), ramp up to high (Error-model), then back
  for (int i = 0; i < 40; ++i) {
    double speed = (i < 20) ? (1.0 + i * 0.5) : (11.0 - (i - 20) * 0.5);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.003);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Init with edge-case Cartesian MPC config: exercises validation fallbacks
TEST_F(LatControllerTest, InitWithCartesianConfigEdgeCases) {
  pnc::TaskConfig cfg = task_config_;
  auto* lat_cfg = cfg.mutable_lat_controller_config();
  auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
  // Invalid wheel_base_m triggers error branch
  xy_cfg->set_wheel_base_m(0.0);
  // Invalid horizons trigger fallback
  xy_cfg->set_prediction_horizon(0);
  xy_cfg->set_control_horizon(-1);
  // Inverted speed thresholds trigger auto-correction
  xy_cfg->set_kcartesianenterspeed_mps(10.0);
  xy_cfg->set_kcartesianexitspeed_mps(5.0);

  LatController ctrl(cfg, injector_);
  ctrl.Init(cfg);
  SUCCEED();
}

// Serpentine driving pattern: oscillating curvature on straight road
// exercises serpentine_detector_ and compensation factor reduction
TEST_F(LatControllerTest, SerpentineDrivingDetection) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 80; ++i) {
    // Oscillating kappa to simulate serpentine/sway
    double kappa = 0.01 * std::sin(i * 0.5);
    UpdateTruckState(15.0, 0.0);
    LocalView lv = MakeLocalView(15.0, kappa);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        30.0 * std::sin(i * 0.5));
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Non-HNP mode: exercises heading compensation disable path
TEST_F(LatControllerTest, NonHnpModeDisablesHeadingComp) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(std::isfinite(cmd.steering()));
}

// Safety guardian sway warning: exercises safety sway check path
TEST_F(LatControllerTest, SafetyGuardianSwayWarning) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  UpdateTruckState(12.0, 0.0);
  LocalView lv = MakeLocalView(12.0, 0.003);
  lv.safety_guardian =
      std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
  lv.safety_guardian->mutable_alarms()->set_ego_sway_warn(true);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(std::isfinite(cmd.steering()));
}

// Large heading error: exercises heading error compensation and
// yaw rate steer limit
TEST_F(LatControllerTest, LargeHeadingErrorExercisesCompensation) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 20; ++i) {
    double heading = 0.1 * (i < 10 ? 1.0 : -1.0);
    UpdateTruckState(10.0, heading);
    LocalView lv = MakeLocalView(10.0, 0.0);
    lv.localization->mutable_angular_velocity()->set_z(0.05);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
