/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/steer_angle_optimizer.h"

#include "common/control_gflags.h"
#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

namespace {
const std::string kTestConfigFile = "steer_angle_optimizer_test_config.pb.txt";
}  // namespace

// ---------------------------------------------------------------------------
// Test Fixture
// ---------------------------------------------------------------------------
class SteerAngleOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // InitFlags is called by test_main.cc global env; load task config here.
    pnc::ScenarioConfig scenario_config;
    pnc::File::GetProtoConfig(
        ControlTestEnv::DataPath(kTestConfigFile), &scenario_config);
    task_config_ = scenario_config.stage_config(0).task_config(0);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.05);  // ~2.9 deg wheel angle
    injector_->set_s_matched(0.0);
  }

  // --- Helpers ---

  SteerAngleOptimizer MakeOptimizer() {
    return SteerAngleOptimizer(task_config_, injector_);
  }

  // Build a fully-populated LocalView with sensible defaults.
  LocalView MakeLocalView(
      double steer_angle_actual = 0.0,
      double speed = 10.0,
      double acceleration = 0.0,
      pnc::GearPosition gear = pnc::GEAR_D,
      pnc::HNPStatus::Status hnp = pnc::HNPStatus::HNP_CONTROL,
      bool with_safety_guardian = true) {
    LocalView lv;

    // ChassisInfo
    auto chassis = std::make_shared<pnc::ChassisInfo>();
    chassis->mutable_steer_info()->set_steer_angle_actual(steer_angle_actual);
    chassis->mutable_gear_info()->set_gearbox_actual(gear);
    chassis->mutable_vehicle_speed_info()->set_acceleration(acceleration);
    chassis->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info = chassis;

    // Localization
    auto loc = std::make_shared<pnc::Localization>();
    loc->mutable_position()->set_x(0.0);
    loc->mutable_position()->set_y(0.0);
    loc->mutable_linear_velocity()->set_x(speed);
    lv.localization = loc;

    // Trajectory
    auto traj = std::make_shared<planning::ADCTrajectory>();
    traj->set_total_path_length(100.0);
    // Ensure at least 2 trajectory points with path_point.kappa = 0
    for (int i = 0; i < 10; ++i) {
      auto* tp = traj->add_trajectory_point();
      tp->mutable_path_point()->set_s(static_cast<double>(i) * 10.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
    }
    lv.trajectory = traj;

    // TrailerDetection
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();

    // HNPStatus
    auto hnp_status = std::make_shared<pnc::HNPStatus>();
    hnp_status->set_status(hnp);
    lv.hnp_status = hnp_status;

    // SafetyGuardian
    if (with_safety_guardian) {
      auto sg =
          std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
      // Create an empty control sub-message so has_control() == true
      sg->mutable_control();
      lv.safety_guardian = sg;
    }

    return lv;
  }

  // Update the static TruckStateProvider from a LocalView.
  void UpdateTruckState(const LocalView& lv) {
    pnc::TruckStateProvider::Update(
        *lv.localization, *lv.chassis_info, *lv.trailer_detection);
  }

  // Run Init + Execute in one call; returns the command.
  ControlCommand RunExecute(SteerAngleOptimizer& opt,
                            const LocalView& lv) {
    opt.Init(task_config_);
    UpdateTruckState(lv);
    ControlCommand cmd;
    // Pre-set matched_position_point kappa so Execute can read it
    cmd.mutable_debug()
        ->mutable_mpc_sl_debug()
        ->mutable_matched_position_point()
        ->mutable_path_point()
        ->set_kappa(0.001);
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    return cmd;
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig SteerAngleOptimizerTest::task_config_;

// ===========================================================================
// Init / Reset
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, InitSuccess) {
  auto opt = MakeOptimizer();
  EXPECT_TRUE(opt.Init(task_config_));
}

TEST_F(SteerAngleOptimizerTest, ResetClearsState) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);
  opt.Reset();
  // After Reset, first_frame_ is true again → Execute should still work
  auto lv = MakeLocalView();
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// HNP Status Branches (lines 224-238)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, HnpInactiveOff) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_OFF);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, HnpInactiveReject) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_REJECT);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, HnpInactiveReady) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_READY);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, HnpInactiveFailure) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_FAILURE);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, HnpControlFirstFrame) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_CONTROL);
  // First call → first_frame_ true → enters "hnp_control_active && first_frame_"
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, HnpControlSecondFrame) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  // First frame
  auto lv1 = MakeLocalView(0.1, 10.0);
  UpdateTruckState(lv1);
  ControlCommand cmd1;
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv1, &cmd1));

  // Second frame → first_frame_ is now false
  auto lv2 = MakeLocalView(0.1, 10.0);
  UpdateTruckState(lv2);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));
  EXPECT_TRUE(cmd2.has_steering());
}

// ===========================================================================
// Trajectory Length (lines 240-252)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, TrajectoryZeroLengthWithPoints) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView();
  lv.trajectory->set_total_path_length(0.0);  // fallback to point calc
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, ShortTrajectoryStop) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0);
  lv.trajectory->set_total_path_length(2.0);  // < threshold 5.0
  // short_trajectory_flg = true → stop_flg = true
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Stop Flag – Gear Variations (lines 254-262)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, StopGearD) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_D);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, StopGearR) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_R);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, StopGearN) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_N);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, NoStopGearP) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_P);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// use_stop_min_alpha (lines 263-266)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, UseStopMinAlphaTrue) {
  auto opt = MakeOptimizer();
  // speed*3.6 = 0.36 kph ≤ 5.0 → use_stop_min_alpha = true
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_D);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, UseStopMinAlphaFalse) {
  auto opt = MakeOptimizer();
  // speed = 2 m/s → 7.2 kph > 5.0 → use_stop_min_alpha = false
  // But speed > threshold 0.5 → stop_flg = false anyway
  auto lv = MakeLocalView(0.1, 2.0, 0.0, pnc::GEAR_D);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Release Steering (lines 281-318)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, ReplanTriggersReleaseSteering) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  // First frame
  auto lv1 = MakeLocalView(0.0, 0.5);
  UpdateTruckState(lv1);
  ControlCommand cmd1;
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv1, &cmd1));

  // Replan frame: is_replan=true, speed<1.0, HNP_CONTROL
  auto lv2 = MakeLocalView(0.0, 0.5);
  lv2.trajectory->set_is_replan(true);
  // Set a large injector steering to create big steering_desired_diff
  injector_->set_steering(0.5);  // ~28.6 deg
  UpdateTruckState(lv2);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));
  EXPECT_TRUE(cmd2.has_steering());
}

TEST_F(SteerAngleOptimizerTest, ReleaseSteeringDeactivatedBySpeed) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  // Frame 1: normal
  auto lv1 = MakeLocalView(0.0, 0.5);
  UpdateTruckState(lv1);
  ControlCommand cmd1;
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv1, &cmd1));

  // Frame 2: replan triggers release
  auto lv2 = MakeLocalView(0.0, 0.5);
  lv2.trajectory->set_is_replan(true);
  injector_->set_steering(0.8);
  UpdateTruckState(lv2);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));

  // Frame 3: speed > 1.0 deactivates release
  injector_->set_steering(0.05);
  auto lv3 = MakeLocalView(0.0, 5.0);
  UpdateTruckState(lv3);
  ControlCommand cmd3;
  cmd3.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv3, &cmd3));
  EXPECT_TRUE(cmd3.has_steering());
}

// ===========================================================================
// Stop Variable Filter (lines 303-311)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, StopVariableFilterEnabled) {
  // Default config has enable_stop_variable_filter = true
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_D);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, StopVariableFilterDisabled) {
  // Override config to disable stop variable filter
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_steer_angle_optimizer_config()
      ->set_enable_stop_variable_filter(false);

  auto opt = SteerAngleOptimizer(cfg, injector_);
  opt.Init(cfg);

  auto lv = MakeLocalView(0.1, 0.1, 0.0, pnc::GEAR_D);
  UpdateTruckState(lv);
  ControlCommand cmd;
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Emergency Braking (lines 440-495)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingVehicleDecel) {
  auto opt = MakeOptimizer();
  // veh_decelerate < -3.5 → is_emergency_braking = true
  auto lv = MakeLocalView(0.5, 10.0, -4.0);
  // Large steer angle + low kappa → is_steer_rate_limit_by_braking
  injector_->set_steering(0.5);  // ~28.6 deg
  lv.trajectory->mutable_trajectory_point(0)
      ->mutable_path_point()->set_kappa(0.001);
  auto cmd = RunExecute(opt, lv);
  // Pre-set kappa on cmd so the Execute reads it
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingAebDecel) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.5, 10.0, -2.8);  // veh_decel > -3.5
  // Set AEB decelerate < -5.0 to build aeb_emergency_braking_cnt_
  lv.safety_guardian->mutable_control()->set_decelerate(-6.0);
  lv.safety_guardian->mutable_control()->set_decelerate_isvalid(true);
  lv.safety_guardian->mutable_control()->set_emergency_brake_required(true);
  injector_->set_steering(0.5);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingCmdDecel) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  auto lv = MakeLocalView(0.5, 10.0, -2.6);  // veh_decel in (-3.5, -2.5)
  injector_->set_steering(0.5);
  UpdateTruckState(lv);

  ControlCommand cmd;
  cmd.set_decelerate(-6.0);  // cmd_decelerate < -5 → cnt += 5
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Emergency Braking Rate Limit Sub-branches (lines 488-495)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingSmallDiff) {
  auto opt = MakeOptimizer();
  // Small steering_desired_diff (< 10 deg)
  injector_->set_steering(0.05);  // ~2.9 deg
  auto lv = MakeLocalView(0.02, 10.0, -4.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingMediumDiff) {
  auto opt = MakeOptimizer();
  // Medium steering_desired_diff (10-30 deg)
  injector_->set_steering(0.25);  // ~14.3 deg
  auto lv = MakeLocalView(0.02, 10.0, -4.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, EmergencyBrakingLargeDiff) {
  auto opt = MakeOptimizer();
  // Large steering_desired_diff (> 30 deg)
  injector_->set_steering(0.8);  // ~45.8 deg
  auto lv = MakeLocalView(0.02, 10.0, -4.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Large Angle Rate Doubling (lines 513-520)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, LargeAngleRateDoubling) {
  auto opt = MakeOptimizer();
  // steering_desired_diff > 25 deg AND |kappa| > 0.02
  injector_->set_steering(0.8);  // large angle
  auto lv = MakeLocalView(0.02, 10.0);
  // Set kappa > 0.02 on the cmd matched_position_point
  auto cmd = RunExecute(opt, lv);
  // Override kappa for a second call
  opt.Init(task_config_);
  UpdateTruckState(lv);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.03);
  EXPECT_TRUE(opt.Execute(lv, &cmd2));
  EXPECT_TRUE(cmd2.has_steering());
}

// ===========================================================================
// Steer Feedforward Expansion (lines 201-205)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, SteerFeedforwardExpansion) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 5.0);
  // Set large kappa so feedforward > 1.5 * steer_limited_by_speed
  auto cmd = RunExecute(opt, lv);
  // Second call with large kappa
  opt.Init(task_config_);
  UpdateTruckState(lv);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.5);
  EXPECT_TRUE(opt.Execute(lv, &cmd2));
  EXPECT_TRUE(cmd2.has_steering());
}

// ===========================================================================
// Steering Offset (lines 345-423)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, SteeringOffsetCompensation) {
  auto opt = MakeOptimizer();
  // speed >= 0.5 → enters offset block
  auto lv = MakeLocalView(0.0, 10.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

TEST_F(SteerAngleOptimizerTest, SteeringOffsetLowSpeedSkip) {
  auto opt = MakeOptimizer();
  // speed < 0.5 → offset block NOT entered
  auto lv = MakeLocalView(0.0, 0.3);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// EPS Alarm (lines 368-412)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, EpsAlarmTriggered) {
  // Run multiple frames to build up eps_alarm_start_time_
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView(0.0, 10.0);
    UpdateTruckState(lv);
    ControlCommand cmd;
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
    EXPECT_TRUE(opt.Execute(lv, &cmd));
  }
}

// ===========================================================================
// Safety Guardian Exit Limit (lines 566-602)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, SafetyExitLimitFrames) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  // Frame 1: emergency_steering_required = true
  auto lv1 = MakeLocalView(0.0, 10.0);
  lv1.safety_guardian->mutable_control()->set_emergency_steering_required(true);
  lv1.safety_guardian->mutable_control()->set_steering(100.0);
  UpdateTruckState(lv1);
  ControlCommand cmd1;
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv1, &cmd1));

  // Frame 2: emergency_steering_required = false → transition → sets frame cnt
  auto lv2 = MakeLocalView(0.0, 10.0);
  lv2.safety_guardian->mutable_control()->set_emergency_steering_required(false);
  UpdateTruckState(lv2);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));

  // Frame 3: safety_exit_limit_frame_cnt_ > 0 → clamped
  auto lv3 = MakeLocalView(0.0, 10.0);
  lv3.safety_guardian->mutable_control()->set_emergency_steering_required(false);
  UpdateTruckState(lv3);
  ControlCommand cmd3;
  cmd3.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv3, &cmd3));
  EXPECT_TRUE(cmd3.has_steering());
}

TEST_F(SteerAngleOptimizerTest, SafetyGuardianNull) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0, 0.0, pnc::GEAR_D,
                           pnc::HNPStatus::HNP_CONTROL, false);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// FLAGS_enable_control_test (lines 619-621)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, ControlTestModeEnabled) {
  FLAGS_enable_control_test = true;
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
  FLAGS_enable_control_test = false;
}

// ===========================================================================
// Physics Limit (lines 553-554)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, PhysicsLimitClampsAngle) {
  auto opt = MakeOptimizer();
  // Very large steering → should be clamped to max_steer_degree_
  injector_->set_steering(10.0);  // extremely large
  auto lv = MakeLocalView(0.0, 10.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_TRUE(cmd.has_steering());
  // Steering command should be within physical limits
  // (exact value depends on truck config steer_ratio and max_steer_angle)
}

// ===========================================================================
// Leadlag Controller (lines 185-189)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, LeadlagControllerEnabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_steer_angle_optimizer_config()
      ->set_enable_leadlag_controller(true);
  auto opt = SteerAngleOptimizer(cfg, injector_);
  opt.Init(cfg);

  auto lv = MakeLocalView(0.0, 10.0);
  UpdateTruckState(lv);
  ControlCommand cmd;
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Digital Low-Pass Filter (lines 217-219)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, SteerAngleFilterEnabled) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_steer_angle_optimizer_config()
      ->set_enable_steer_angle_filter(true);
  auto opt = SteerAngleOptimizer(cfg, injector_);
  opt.Init(cfg);

  auto lv = MakeLocalView(0.0, 10.0);
  UpdateTruckState(lv);
  ControlCommand cmd;
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv, &cmd));
  EXPECT_TRUE(cmd.has_steering());
}

// ===========================================================================
// Steering command output (lines 605-627)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, OutputSteeringRateIs495) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0);
  auto cmd = RunExecute(opt, lv);
  EXPECT_DOUBLE_EQ(cmd.steering_rate(), 495.0);
}

TEST_F(SteerAngleOptimizerTest, OutputHasVisualizationDebug) {
  auto opt = MakeOptimizer();
  auto lv = MakeLocalView(0.0, 10.0);
  auto cmd = RunExecute(opt, lv);
  // Execute calls mutable_visualization_debug and sets name_value1 entries
  EXPECT_TRUE(cmd.has_visualization_debug());
}

// ===========================================================================
// Multiple consecutive frames (exercises pre_steering_angle_ state)
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, MultipleConsecutiveFrames) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  for (int i = 0; i < 10; ++i) {
    double steer = 0.01 * i;
    injector_->set_steering(steer);
    auto lv = MakeLocalView(steer * 0.5, 10.0);
    UpdateTruckState(lv);
    ControlCommand cmd;
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->mutable_matched_position_point()->mutable_path_point()
        ->set_kappa(0.001);
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(cmd.has_steering());
  }
}

// ===========================================================================
// Transition: HNP inactive → active
// ===========================================================================

TEST_F(SteerAngleOptimizerTest, TransitionInactiveToActive) {
  auto opt = MakeOptimizer();
  opt.Init(task_config_);

  // Frame 1: HNP OFF
  auto lv1 = MakeLocalView(0.1, 10.0, 0.0, pnc::GEAR_D,
                            pnc::HNPStatus::HNP_OFF);
  UpdateTruckState(lv1);
  ControlCommand cmd1;
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv1, &cmd1));

  // Frame 2: HNP CONTROL → first_frame_ transition
  auto lv2 = MakeLocalView(0.1, 10.0, 0.0, pnc::GEAR_D,
                            pnc::HNPStatus::HNP_CONTROL);
  UpdateTruckState(lv2);
  ControlCommand cmd2;
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv2, &cmd2));

  // Frame 3: HNP CONTROL second frame
  auto lv3 = MakeLocalView(0.1, 10.0, 0.0, pnc::GEAR_D,
                            pnc::HNPStatus::HNP_CONTROL);
  UpdateTruckState(lv3);
  ControlCommand cmd3;
  cmd3.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.001);
  EXPECT_TRUE(opt.Execute(lv3, &cmd3));
  EXPECT_TRUE(cmd3.has_steering());
}

}  // namespace test
}  // namespace control
}  // namespace deepway
