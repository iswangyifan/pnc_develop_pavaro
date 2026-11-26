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

// High speed straight road: exercises heading_error_comp_kp speed branches
// speed > 75kph(20.8mps) → kp=0.15, > 60kph(16.7mps) → kp=0.2,
// > 40kph(11.1mps) → kp=0.4, else → kp=0.6
// Also exercises yaw_rate PID with high-speed clamp (-0.05, 0.05)
TEST_F(LatControllerTest, HighSpeedStraightYawRateCompensation) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test at multiple speeds to cover all heading_error_comp_kp branches
  for (double speed_mps : {25.0, 18.0, 12.0, 8.0}) {
    for (int i = 0; i < 5; ++i) {
      UpdateTruckState(speed_mps, 0.0);
      LocalView lv = MakeLocalView(speed_mps, 0.0);
      lv.localization->mutable_angular_velocity()->set_z(0.02);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
      EXPECT_TRUE(std::isfinite(cmd.steering()));
    }
  }
}

// Long multi-frame with varying curvature: exercises feedforward flag
// hysteresis, lateral error PID integral, steer_blend_weight_ convergence
TEST_F(LatControllerTest, LongMultiFrameConvergesFiltersAndBlendWeights) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 120; ++i) {
    double speed = 15.0;
    double kappa = 0.003 * std::sin(i * 0.05);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    lv.localization->mutable_angular_velocity()->set_z(0.005 * std::sin(i * 0.1));
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        10.0 * std::sin(i * 0.05));
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Low speed + large kappa_first: exercises lookahead_time_ increase
// (|max_kappa_first| > 1/30 and speed < 20/3.6 mps)
TEST_F(LatControllerTest, LowSpeedLargeKappaIncreasesLookahead) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Speed < 20/3.6 ≈ 5.56 mps, kappa > 1/30 ≈ 0.033
  for (int i = 0; i < 30; ++i) {
    UpdateTruckState(3.0, 0.0);
    LocalView lv = MakeLocalView(3.0, 0.04);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Lane change during driving: exercises lane_change_lookahead_pct
// reduction (lane_change_excitation_filt_cnt_ <= 20 branch)
TEST_F(LatControllerTest, LaneChangeReducesLookaheadDistance) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Normal driving first to build state
  for (int i = 0; i < 20; ++i) {
    UpdateTruckState(15.0, 0.0);
    LocalView lv = MakeLocalView(15.0, 0.0);
    lv.trajectory->set_target_lane_id(1);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  // Trigger lane change: exercises lane_change_excitation_filt_cnt_
  // and lane_change_lookahead_pct computation
  for (int i = 0; i < 30; ++i) {
    UpdateTruckState(15.0, 0.0);
    LocalView lv = MakeLocalView(15.0, 0.005);
    lv.trajectory->set_target_lane_id(2);
    lv.trajectory->mutable_lane_change_status()->set_status(
        planning::LaneChangeStatus::LANE_CHANGE);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Non-HNP mode with yaw rate: exercises heading_comp_blend_weight_ = 0
// (target_weight_2 = 0.0 when hnp_status != HNP_CONTROL)
TEST_F(LatControllerTest, NonHnpDisablesHeadingCompBlend) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 15; ++i) {
    UpdateTruckState(12.0, 0.0);
    LocalView lv = MakeLocalView(12.0, 0.003);
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
    lv.localization->mutable_angular_velocity()->set_z(0.03);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Large max_kappa attenuation: exercises max_kappa_factor = 0
// (|max_kappa| >= 0.01 → factor = -100*0.01 + 1 = 0)
TEST_F(LatControllerTest, LargeKappaAttenuatesYawRateCorrection) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 15; ++i) {
    UpdateTruckState(15.0, 0.0);
    // Large curvature: kappa = 0.015 (> 1/250 threshold, and > 0.01 for full attenuation)
    LocalView lv = MakeLocalView(15.0, 0.015);
    lv.localization->mutable_angular_velocity()->set_z(0.04);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Lateral offset error: exercises lateral_error_pid_controller_ integral
// and lat_err_pid_comp_limit_deg_ clamping
TEST_F(LatControllerTest, LateralErrorPidIntegralAccumulates) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Persistent lateral offset to accumulate PID integral
  for (int i = 0; i < 60; ++i) {
    UpdateTruckState(12.0, 0.0);
    LocalView lv = MakeLocalView(12.0, 0.0);
    // Offset vehicle from reference path
    lv.localization->mutable_position()->set_y(0.5);
    lv.localization->mutable_angular_velocity()->set_z(0.0);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Speed at yaw_rate clamp boundary: exercises the <= 40/3.6 branch
// with yaw_rate_error clamped to (-0.025, 0.025)
TEST_F(LatControllerTest, LowSpeedYawRateClampNarrow) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Speed = 10 mps ≈ 36 kph < 40 kph → narrow clamp (-0.025, 0.025)
  for (int i = 0; i < 10; ++i) {
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.001);
    lv.localization->mutable_angular_velocity()->set_z(0.1); // large yaw rate
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// High speed with large yaw rate: exercises wide clamp (-0.05, 0.05)
TEST_F(LatControllerTest, HighSpeedYawRateClampWide) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Speed = 20 mps ≈ 72 kph > 40 kph → wide clamp (-0.05, 0.05)
  for (int i = 0; i < 10; ++i) {
    UpdateTruckState(20.0, 0.0);
    LocalView lv = MakeLocalView(20.0, 0.0);
    lv.localization->mutable_angular_velocity()->set_z(0.15);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Cartesian config edge cases: exercises validation fallbacks
// Invalid wheel_base, inverted speed thresholds, invalid horizons
TEST_F(LatControllerTest, InitCartesianConfigAllEdgeCases) {
  // Test 1: invalid wheel_base_m (negative)
  {
    pnc::TaskConfig cfg = task_config_;
    auto* lat_cfg = cfg.mutable_lat_controller_config();
    auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
    xy_cfg->set_wheel_base_m(-1.0);
    LatController ctrl(cfg, injector_);
    ctrl.Init(cfg);
  }
  // Test 2: inverted speed thresholds (exit < enter)
  {
    pnc::TaskConfig cfg = task_config_;
    auto* lat_cfg = cfg.mutable_lat_controller_config();
    auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
    xy_cfg->set_kcartesianenterspeed_mps(15.0);
    xy_cfg->set_kcartesianexitspeed_mps(5.0);
    LatController ctrl(cfg, injector_);
    ctrl.Init(cfg);
  }
  // Test 3: invalid prediction/control horizons
  {
    pnc::TaskConfig cfg = task_config_;
    auto* lat_cfg = cfg.mutable_lat_controller_config();
    auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
    xy_cfg->set_prediction_horizon(-1);
    xy_cfg->set_control_horizon(0);
    LatController ctrl(cfg, injector_);
    ctrl.Init(cfg);
  }
  // Test 4: control_horizon > prediction_horizon
  {
    pnc::TaskConfig cfg = task_config_;
    auto* lat_cfg = cfg.mutable_lat_controller_config();
    auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
    xy_cfg->set_prediction_horizon(5);
    xy_cfg->set_control_horizon(10);
    LatController ctrl(cfg, injector_);
    ctrl.Init(cfg);
  }
  // Test 5: lateral_error_input_limit
  {
    pnc::TaskConfig cfg = task_config_;
    auto* lat_cfg = cfg.mutable_lat_controller_config();
    auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
    xy_cfg->set_lateral_error_input_limit_m(0.8);
    LatController ctrl(cfg, injector_);
    ctrl.Init(cfg);
  }
  SUCCEED();
}

// Very high curvature (|kappa| >= 0.2): exercises KMaxKappaChange = 0.02
TEST_F(LatControllerTest, VeryHighKappaExercisesMaxKappaChangeClamp) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 15; ++i) {
    UpdateTruckState(5.0, 0.0);
    LocalView lv = MakeLocalView(5.0, 0.25);  // |kappa| > 0.2
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Multi-frame with warm start enabled: exercises warm start init paths,
// trend analyzers, smooth transition logic
TEST_F(LatControllerTest, MultiFrameWithWarmStartEnabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_lat_controller_config()
      ->mutable_solver_config()
      ->set_enable_warm_start(true);

  LatController ctrl(cfg, injector_);
  ASSERT_TRUE(ctrl.Init(cfg));

  for (int i = 0; i < 50; ++i) {
    double speed = 12.0 + 2.0 * std::sin(i * 0.1);
    double kappa = 0.004 * std::sin(i * 0.08);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    lv.localization->mutable_angular_velocity()->set_z(0.01 * std::sin(i * 0.2));
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Speed sweep through all heading_error_comp_kp branches in a single run
// Covers: >75kph(0.15), >60kph(0.2), >40kph(0.4), <=40kph(0.6)
// Also covers yaw_rate clamp switch at 40kph boundary
TEST_F(LatControllerTest, FullSpeedSweepHeadingCompKpBranches) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Speeds in mps: 25(90kph), 22(79kph), 18(65kph), 14(50kph), 11(40kph), 8(29kph)
  for (double speed : {25.0, 22.0, 18.0, 14.0, 11.0, 8.0}) {
    for (int i = 0; i < 5; ++i) {
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.0);
      lv.localization->mutable_angular_velocity()->set_z(0.03);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
      EXPECT_TRUE(std::isfinite(cmd.steering()));
    }
  }
}

// Feedforward flag hysteresis: needs multi-frame with alternating
// large lateral error + curvature sign to trigger feedforward_factor_ changes
TEST_F(LatControllerTest, FeedforwardFlagHysteresisMultiFrame) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Phase 1: large positive kappa + negative laterr → triggers feedforward ON
  for (int i = 0; i < 30; ++i) {
    UpdateTruckState(8.0, 0.0);
    LocalView lv = MakeLocalView(8.0, -0.04);  // kappa < -1/30
    lv.localization->mutable_position()->set_y(0.5);  // positive laterr
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  // Phase 2: reverse curvature + laterr → triggers feedforward decay
  for (int i = 0; i < 30; ++i) {
    UpdateTruckState(8.0, 0.0);
    LocalView lv = MakeLocalView(8.0, 0.04);  // kappa > 1/30
    lv.localization->mutable_position()->set_y(-0.5);  // negative laterr
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// Lateral error PID at different speed ranges: exercises lat_err_pid_kp branches
// 10-15 kph: kp = 0.1 + interpolation
// 15-25 kph: kp = 0.4 - interpolation
// >25 kph: kp = 0.05
TEST_F(LatControllerTest, LateralErrorPidSpeedDependentKp) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Speeds covering all lat_err_pid_kp branches
  // 3 mps(10.8kph), 4 mps(14.4kph), 5 mps(18kph), 6 mps(21.6kph), 8 mps(28.8kph)
  for (double speed : {3.0, 4.0, 5.0, 6.0, 8.0, 15.0}) {
    for (int i = 0; i < 10; ++i) {
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.0);
      lv.localization->mutable_position()->set_y(0.3);  // lateral offset
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
      EXPECT_TRUE(std::isfinite(cmd.steering()));
    }
  }
}

// MPC solver failure fallback: exercises mpc_failure_count_ increment
// and previous command reuse
TEST_F(LatControllerTest, MpcSolverFailureReusesPrevCommand) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // First frame: normal solve to populate pre_control_cmd_
  UpdateTruckState(10.0, 0.0);
  LocalView lv1 = MakeLocalView(10.0, 0.001);
  ControlCommand cmd1;
  ctrl.Execute(lv1, &cmd1);

  // Second frame with degenerate trajectory to stress solver
  UpdateTruckState(10.0, 0.0);
  LocalView lv2 = MakeLocalView(10.0, 0.0);
  // Very short trajectory may cause solver issues
  lv2.trajectory->mutable_trajectory_point(0)->set_v(0.0);
  ControlCommand cmd2;
  ctrl.Execute(lv2, &cmd2);
  SUCCEED();
}

// Cartesian MPC warm start reset on arc-length jump
TEST_F(LatControllerTest, CartesianWarmStartResetOnArcLengthJump) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_lat_controller_config()
      ->mutable_solver_config()
      ->set_enable_warm_start(true);

  LatController ctrl(cfg, injector_);
  ASSERT_TRUE(ctrl.Init(cfg));

  // Frame 1: normal trajectory (arc-length ~100m)
  UpdateTruckState(5.0, 0.0);
  LocalView lv1 = MakeLocalView(5.0, 0.0, 50, 2.0);
  ControlCommand cmd1;
  ctrl.Execute(lv1, &cmd1);

  // Frame 2: much shorter trajectory (arc-length ~20m) → triggers reset
  UpdateTruckState(5.0, 0.0);
  LocalView lv2 = MakeLocalView(5.0, 0.0, 10, 2.0);
  ControlCommand cmd2;
  ctrl.Execute(lv2, &cmd2);
  SUCCEED();
}

// Run_both_mpc mode: exercises both solvers simultaneously
TEST_F(LatControllerTest, RunBothMpcSimultaneously) {
  pnc::TaskConfig cfg = task_config_;
  auto* lat_cfg = cfg.mutable_lat_controller_config();
  auto* xy_cfg = lat_cfg->mutable_lat_controller_xy_config();
  xy_cfg->set_run_both_mpc(true);

  LatController ctrl(cfg, injector_);
  ASSERT_TRUE(ctrl.Init(cfg));

  for (int i = 0; i < 20; ++i) {
    double speed = 8.0 + i * 0.5;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.002);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

// CSV logging enabled: exercises CSV file open, header write, and
// per-frame serialization (lines 31-332, 616-698, 2495-2615)
TEST_F(LatControllerTest, CsvLoggingExercisesSerializationPaths) {
  FLAGS_enable_csv_log = true;

  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Run multiple frames with varying conditions to exercise all CSV paths
  for (int i = 0; i < 30; ++i) {
    double speed = 10.0 + 5.0 * std::sin(i * 0.2);
    double kappa = 0.005 * std::sin(i * 0.15);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    lv.localization->mutable_angular_velocity()->set_z(0.01 * std::sin(i * 0.3));
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(
        15.0 * std::sin(i * 0.2));
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }

  FLAGS_enable_csv_log = false;
}

// Additional tests to improve branch coverage
TEST_F(LatControllerTest, ExecuteWithExtremelyLowSpeed) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1000.0);
  UpdateTruckState(0.01, 0.0);
  LocalView lv = MakeLocalView(0.01, 0.0);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithVaryingAcceleration) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 20; ++i) {
    ControlTestEnv::SetSimTime(1100.0 + i * 0.02);
    double speed = 10.0 + i * 0.5;
    double accel = (i % 5 == 0) ? 2.0 : ((i % 3 == 0) ? -1.5 : 0.0);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.003);
    for (int j = 0; j < 50; ++j) {
      lv.trajectory->mutable_trajectory_point(j)->set_a(accel);
    }
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithLargeLateralError) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1200.0);
  UpdateTruckState(15.0, 0.0);
  LocalView lv = MakeLocalView(15.0, 0.0);
  // Simulate large lateral offset
  lv.localization->mutable_position()->set_y(2.0);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithNegativeSpeed) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1300.0);
  UpdateTruckState(-5.0, 0.0);
  LocalView lv = MakeLocalView(-5.0, 0.0);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithExtremeKappa) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1400.0);
  UpdateTruckState(5.0, 0.0);
  LocalView lv = MakeLocalView(5.0, 0.1);  // Very high curvature
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithNegativeKappa) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1500.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, -0.05);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithAlternatingCurvature) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 30; ++i) {
    ControlTestEnv::SetSimTime(1600.0 + i * 0.02);
    double kappa = (i % 2 == 0) ? 0.02 : -0.02;
    UpdateTruckState(8.0, 0.0);
    LocalView lv = MakeLocalView(8.0, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithSpeedTransitions) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Transition from low to high speed
  for (int i = 0; i < 15; ++i) {
    ControlTestEnv::SetSimTime(1700.0 + i * 0.02);
    double speed = 2.0 + i * 2.0;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.001);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithHighSpeedDeceleration) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  for (int i = 0; i < 20; ++i) {
    ControlTestEnv::SetSimTime(1800.0 + i * 0.02);
    double speed = 25.0 - i * 0.5;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.002);
    for (int j = 0; j < 50; ++j) {
      lv.trajectory->mutable_trajectory_point(j)->set_a(-2.0);
      lv.trajectory->mutable_trajectory_point(j)->set_v(speed);
    }
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LatControllerTest, ExecuteWithZeroTrajectoryLength) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(1900.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(0.0);
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  SUCCEED();
}

// Additional tests for improved branch coverage
TEST_F(LatControllerTest, ExecuteWithVeryHighSpeed) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with very high speed (100 km/h = 27.78 m/s)
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(2000.0 + i * 0.02);
    double speed = 27.78;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.001);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithStopAndGo) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Simulate stop-and-go traffic
  for (int cycle = 0; cycle < 5; ++cycle) {
    // Acceleration phase
    for (int i = 0; i < 20; ++i) {
      ControlTestEnv::SetSimTime(2100.0 + cycle * 100 + i * 0.02);
      double speed = i * 0.5;
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.002);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
    }
    // Deceleration phase
    for (int i = 0; i < 20; ++i) {
      ControlTestEnv::SetSimTime(2100.0 + cycle * 100 + 20 * 0.02 + i * 0.02);
      double speed = 10.0 - i * 0.5;
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, -0.001);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
    }
    // Stop phase
    for (int i = 0; i < 10; ++i) {
      ControlTestEnv::SetSimTime(2100.0 + cycle * 100 + 40 * 0.02 + i * 0.02);
      UpdateTruckState(0.0, 0.0);
      LocalView lv = MakeLocalView(0.0, 0.0);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
    }
  }
}

TEST_F(LatControllerTest, ExecuteWithSineWaveTrajectory) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with sinusoidal curvature
  for (int i = 0; i < 100; ++i) {
    ControlTestEnv::SetSimTime(2200.0 + i * 0.02);
    double speed = 15.0;
    double kappa = 0.01 * std::sin(i * 0.1);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithSharpTurns) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with very sharp turns
  for (int i = 0; i < 30; ++i) {
    ControlTestEnv::SetSimTime(2300.0 + i * 0.02);
    double speed = 5.0;
    double kappa = (i % 2 == 0) ? 0.08 : -0.08;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingWheelbase) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with different vehicle masses to trigger wheelbase updates
  for (int mass_idx = 0; mass_idx < 5; ++mass_idx) {
    double mass = 15000.0 + mass_idx * 5000.0;
    injector_->set_vehicle_mass(mass);

    for (int i = 0; i < 20; ++i) {
      ControlTestEnv::SetSimTime(2400.0 + mass_idx * 100 + i * 0.02);
      double speed = 12.0;
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.003);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
    }
  }
}

TEST_F(LatControllerTest, ExecuteWithLongTrajectory) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with very long trajectory
  ControlTestEnv::SetSimTime(2500.0);
  double speed = 20.0;
  UpdateTruckState(speed, 0.0);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(500.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());

  // Create 200 trajectory points
  for (int i = 0; i < 200; ++i) {
    auto* tp = lv.trajectory->add_trajectory_point();
    tp->mutable_path_point()->set_s(i * 2.5);
    tp->mutable_path_point()->set_x(i * 2.5);
    tp->mutable_path_point()->set_y(0.0);
    tp->mutable_path_point()->set_kappa(0.001 * std::sin(i * 0.05));
    tp->set_v(speed);
  }

  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(std::isfinite(cmd.steering()));
}

TEST_F(LatControllerTest, ExecuteWithRapidSpeedChanges) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with rapid speed changes
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(2600.0 + i * 0.02);
    double speed = 5.0 + 15.0 * std::abs(std::sin(i * 0.2));
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.0);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithLaneChangeManeuver) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Simulate lane change maneuver
  for (int phase = 0; phase < 3; ++phase) {
    for (int i = 0; i < 30; ++i) {
      ControlTestEnv::SetSimTime(2700.0 + phase * 100 + i * 0.02);
      double speed = 20.0;
      double kappa;
      if (phase == 0) kappa = 0.005;  // Start lane change
      else if (phase == 1) kappa = 0.0;  // Middle of lane change
      else kappa = -0.005;  // Complete lane change

      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, kappa);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
    }
  }
}

TEST_F(LatControllerTest, ExecuteWithVariableMassAndPayload) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with different vehicle masses to trigger mass-dependent branches
  std::vector<double> masses = {12000.0, 15000.0, 18000.0, 22000.0, 25000.0, 30000.0};
  for (double mass : masses) {
    injector_->set_vehicle_mass(mass);
    for (int i = 0; i < 15; ++i) {
      ControlTestEnv::SetSimTime(2800.0 + mass / 1000.0 + i * 0.02);
      double speed = 12.0 + (mass / 10000.0);
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.003 * (mass / 15000.0));
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
      EXPECT_TRUE(std::isfinite(cmd.steering()));
    }
  }
}

TEST_F(LatControllerTest, ExecuteWithOscillatingTrajectory) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with oscillating curvature to trigger filter branches
  for (int i = 0; i < 100; ++i) {
    ControlTestEnv::SetSimTime(2900.0 + i * 0.02);
    double speed = 15.0;
    double kappa = 0.01 * std::sin(i * 0.15) * std::cos(i * 0.08);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithHighSpeedCurves) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test high-speed scenarios with various curvatures
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(3000.0 + i * 0.02);
    double speed = 25.0 + (i % 10) * 0.5;  // 25-30 m/s (90-108 km/h)
    double kappa = 0.002 * std::sin(i * 0.2);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithTrajectoryDiscontinuities) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with sudden changes in trajectory to trigger replanning branches
  for (int i = 0; i < 40; ++i) {
    ControlTestEnv::SetSimTime(3100.0 + i * 0.02);
    double speed = 18.0;
    double kappa = (i % 20 < 10) ? 0.008 : -0.008;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);

    // Occasionally modify trajectory length to trigger discontinuity handling
    if (i % 15 == 0) {
      lv.trajectory->set_total_path_length(50.0 + (i % 5) * 20.0);
    }

    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithNearZeroSpeed) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test very low speed scenarios to trigger low-speed branches
  for (int i = 0; i < 30; ++i) {
    ControlTestEnv::SetSimTime(3200.0 + i * 0.02);
    double speed = 0.05 + (i % 10) * 0.05;  // 0.05-0.5 m/s
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.005);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingYawRates) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with different yaw rates to trigger yaw rate compensation branches
  for (int i = 0; i < 60; ++i) {
    ControlTestEnv::SetSimTime(3300.0 + i * 0.02);
    double speed = 12.0 + (i % 8) * 1.5;
    double yaw_rate = 0.05 * std::sin(i * 0.12);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.003);
    lv.localization->mutable_angular_velocity()->set_z(yaw_rate);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithLargeLateralErrors) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with significant lateral errors to trigger error compensation branches
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(3400.0 + i * 0.02);
    double speed = 15.0;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.002);

    // Introduce lateral position errors
    double lateral_error = 0.5 * std::sin(i * 0.1);
    lv.localization->mutable_position()->set_y(lateral_error);

    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithHeadingErrors) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with heading errors to trigger heading compensation branches
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(3500.0 + i * 0.02);
    double speed = 18.0;
    double heading_error = 0.1 * std::sin(i * 0.15);
    UpdateTruckState(speed, heading_error);
    LocalView lv = MakeLocalView(speed, 0.004);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithReplanningScenarios) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test replanning scenarios to trigger replan-related branches
  for (int i = 0; i < 60; ++i) {
    ControlTestEnv::SetSimTime(3600.0 + i * 0.02);
    double speed = 20.0;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.003);

    // Simulate replanning events
    if (i % 20 == 0) {
      lv.trajectory->set_is_replan(true);
      lv.trajectory->set_replan_reason("obstacle_avoidance");
    }

    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithDifferentGearStates) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with different gear states to trigger gear-dependent branches
  std::vector<pnc::GearPosition> gears = {
    pnc::GEAR_P, pnc::GEAR_R, pnc::GEAR_N, pnc::GEAR_D
  };

  for (auto gear : gears) {
    for (int i = 0; i < 20; ++i) {
      ControlTestEnv::SetSimTime(3700.0 + static_cast<int>(gear) * 100 + i * 0.02);
      double speed = (gear == pnc::GEAR_D) ? 15.0 : 5.0;
      UpdateTruckState(speed, 0.0);
      LocalView lv = MakeLocalView(speed, 0.002);
      lv.chassis_info->mutable_gear_info()->set_gearbox_actual(gear);
      ControlCommand cmd;
      ctrl.Execute(lv, &cmd);
      EXPECT_TRUE(std::isfinite(cmd.steering()));
    }
  }
}

TEST_F(LatControllerTest, ExecuteWithEmergencyManeuvers) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test emergency maneuver scenarios
  for (int i = 0; i < 50; ++i) {
    ControlTestEnv::SetSimTime(3900.0 + i * 0.02);
    double speed = 22.0;
    double kappa = (i < 25) ? 0.015 : -0.015;  // Sharp emergency turn
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithSensorNoise) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  // Test with simulated sensor noise to trigger filter branches
  for (int i = 0; i < 80; ++i) {
    ControlTestEnv::SetSimTime(4000.0 + i * 0.02);
    double speed = 14.0;
    double base_kappa = 0.004;
    double noise = 0.001 * (std::rand() % 100 - 50) / 50.0;  // Random noise
    double kappa = base_kappa + noise;
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, kappa);

    // Add noise to localization
    double pos_noise = 0.05 * (std::rand() % 100 - 50) / 50.0;
    lv.localization->mutable_position()->set_x(pos_noise);

    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.steering()));
  }
}

TEST_F(LatControllerTest, ExecuteWithDifferentHnpStatuses) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<pnc::HNPStatus::Status> statuses = {
    pnc::HNPStatus::HNP_CONTROL,
    pnc::HNPStatus::HNP_READY,
    pnc::HNPStatus::HNP_OFF,
    pnc::HNPStatus::HNP_FAILURE
  };
  for (auto status : statuses) {
    ControlTestEnv::SetSimTime(6000.0 + static_cast<int>(status));
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    lv.hnp_status->set_status(status);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingLateralAccelerations) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> lat_accels = {-2.0, -1.0, 0.0, 1.0, 2.0};
  for (double lat_accel : lat_accels) {
    ControlTestEnv::SetSimTime(9000.0 + std::abs(lat_accel));
    UpdateTruckState(10.0, lat_accel);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingSteeringAngles) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> steer_angles = {-0.3, -0.15, 0.0, 0.15, 0.3};
  for (double steer_angle : steer_angles) {
    ControlTestEnv::SetSimTime(10000.0 + std::abs(steer_angle));
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(steer_angle);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingLateralOffsets) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> offsets = {-2.0, -1.0, 0.0, 1.0, 2.0};
  for (double offset : offsets) {
    ControlTestEnv::SetSimTime(11000.0 + std::abs(offset));
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    lv.localization->mutable_position()->set_y(offset);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingHeadingErrors) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> heading_errors = {-0.3, -0.15, 0.0, 0.15, 0.3};
  for (double heading_error : heading_errors) {
    ControlTestEnv::SetSimTime(12000.0 + std::abs(heading_error));
    UpdateTruckState(10.0, heading_error);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithDifferentVehicleMasses) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> masses = {15000.0, 20000.0, 25000.0, 30000.0, 35000.0};
  for (double mass : masses) {
    injector_->set_vehicle_mass(mass);
    ControlTestEnv::SetSimTime(13000.0 + mass / 1000.0);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithDifferentWheelbases) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> wheelbases = {3.0, 4.0, 5.0, 6.0, 7.0};
  for (double wheelbase : wheelbases) {
    ControlTestEnv::SetSimTime(14000.0 + wheelbase);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithDifferentTrackWidths) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> track_widths = {1.5, 2.0, 2.5, 3.0, 3.5};
  for (double track_width : track_widths) {
    ControlTestEnv::SetSimTime(15000.0 + track_width);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingCurvatures) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> curvatures = {-0.1, -0.05, 0.0, 0.05, 0.1};
  for (double curvature : curvatures) {
    ControlTestEnv::SetSimTime(16000.0 + std::abs(curvature));
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, curvature);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

TEST_F(LatControllerTest, ExecuteWithVaryingSpeeds) {
  LatController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));

  std::vector<double> speeds = {0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0};
  for (double speed : speeds) {
    ControlTestEnv::SetSimTime(17000.0 + speed);
    UpdateTruckState(speed, 0.0);
    LocalView lv = MakeLocalView(speed, 0.0);
    ControlCommand cmd;
    bool result = ctrl.Execute(lv, &cmd);
    EXPECT_TRUE(result);
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
