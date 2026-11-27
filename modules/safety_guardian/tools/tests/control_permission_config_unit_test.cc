/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

#include "common/config/safety_guardian_config_loader.h"

#include "common/permission/control_permission.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;

void Expect(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

SafetyGuardianConfig LoadConfigText(const std::string& text,
                                    const std::string& suffix) {
  const std::string path = "/tmp/control_permission_config_" + suffix;
  {
    std::ofstream output(path);
    output << text;
  }
  SafetyGuardianConfig config;
  std::string error;
  Expect(LoadSafetyGuardianConfig(path, &config, &error), error);
  std::remove(path.c_str());
  return config;
}

void TestLegacyCompatibilityAndNewKeyPrecedence() {
  const auto legacy = LoadConfigText(
      "control_authority.configured_level = ALERT_ONLY\n"
      "control_authority.recovery_stable_sec = 2.5\n",
      "legacy.conf");
  Expect(legacy.control_permission.configured_level ==
             ControlPermissionLevel::ALERT_ONLY,
         "legacy configured level is accepted");
  Expect(legacy.control_permission.recovery_stable_sec == 2.5,
         "legacy recovery interval is accepted");

  const auto new_first = LoadConfigText(
      "control_permission.configured_level = LONGITUDINAL_LATERAL\n"
      "control_authority.configured_level = ALERT_ONLY\n"
      "control_permission.recovery_stable_sec = 0.75\n"
      "control_authority.recovery_stable_sec = 5.0\n",
      "new_first.conf");
  Expect(new_first.control_permission.configured_level ==
             ControlPermissionLevel::LONGITUDINAL_LATERAL,
         "new configured level wins when written first");
  Expect(new_first.control_permission.recovery_stable_sec == 0.75,
         "new recovery interval wins when written first");

  const auto legacy_first = LoadConfigText(
      "control_authority.configured_level = INVALID_LEGACY_VALUE\n"
      "control_permission.configured_level = LONGITUDINAL_BRAKE\n",
      "legacy_first.conf");
  Expect(legacy_first.control_permission.configured_level ==
             ControlPermissionLevel::LONGITUDINAL_BRAKE,
         "new configured level ignores an earlier legacy value");

  const auto monitor_only = LoadConfigText(
      "control_permission.configured_level = MONITOR_ONLY\n",
      "monitor_only.conf");
  Expect(monitor_only.control_permission.configured_level ==
             ControlPermissionLevel::MONITOR_ONLY,
         "MONITOR_ONLY configured level is accepted");
  Expect(!AllowsAlarmEmission(ControlPermissionLevel::MONITOR_ONLY),
         "MONITOR_ONLY does not allow alarm emission");
  Expect(AllowsAlarmEmission(ControlPermissionLevel::ALERT_ONLY),
         "ALERT_ONLY allows alarm emission");
}

void TestRiskConfirmationConfiguration() {
  Expect(SafetyGuardianConfig{}.risk
                 .min_obstacle_tracking_times_for_upgrade == 2,
         "obstacle tracking-count upgrade gate defaults to strictly above 2");
  const auto config = LoadConfigText(
      "risk.confirmation_max_gap_sec = 0.5\n"
      "risk.min_obstacle_tracking_times_for_upgrade = 3\n"
      "planning_monitor.road_departure_upgrade_enabled = false\n"
      "planning_monitor.sway_upgrade_enabled = false\n"
      "classified_risk.front_vehicle_collision.imminent_ttc_sec = 2.2\n"
      "classified_risk.front_vru_collision.imminent_ttc_sec = 2.3\n"
      "classified_risk.wrong_way_vehicle.imminent_ttc_sec = 2.2\n"
      "classified_risk.wrong_way_vehicle.upgrade_enabled = false\n"
      "classified_risk.wrong_way_vehicle.min_imminent_overlap_ratio = 0.25\n"
      "classified_risk.wrong_way_vehicle.upgrade_max_speed_mps = 2.0\n"
      "platoon.imminent_ttc_sec = 2.1\n",
      "risk.conf");
  Expect(config.risk.confirmation_max_gap_sec == 0.5 &&
             config.risk.min_obstacle_tracking_times_for_upgrade == 3 &&
             !config.planning_monitor.road_departure_upgrade_enabled &&
             !config.planning_monitor.sway_upgrade_enabled &&
             config.classified_risk.front_vehicle_collision.imminent_ttc_sec == 2.2 &&
             config.classified_risk.front_vru_collision.imminent_ttc_sec == 2.3 &&
             config.classified_risk.wrong_way_vehicle.imminent_ttc_sec == 2.2 &&
             !config.classified_risk.wrong_way_vehicle.upgrade_enabled &&
             config.classified_risk.wrong_way_vehicle.min_imminent_overlap_ratio ==
                 0.25 &&
             config.platoon_safety.imminent_ttc_sec == 2.1,
         "risk escalation configuration is loaded");
  const std::string path = "/tmp/control_permission_config_invalid_risk.conf";
  for (const auto& text : {"risk.confirmation_max_gap_sec = 0\n",
                           "risk.min_obstacle_tracking_times_for_upgrade = -1\n",
                           "risk.min_obstacle_tracking_times_for_upgrade = 2.5\n",
                           "risk.min_obstacle_tracking_times_for_upgrade = nan\n",
                           "risk.min_obstacle_tracking_times_for_upgrade = inf\n",
                           "classified_risk.front_vehicle_collision.hard_brake_decel_mps2 = 0\n",
                           "classified_risk.front_vru_collision.hard_brake_decel_mps2 = 0\n",
                           "platoon.hard_brake_decel_mps2 = 0\n",
                           "classified_risk.wrong_way_vehicle.hard_brake_decel_mps2 = 0\n"}) {
    {
      std::ofstream output(path);
      output << text;
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "invalid risk confirmation/TTC configuration is rejected");
  }
  std::remove(path.c_str());
}

void TestSideCollisionGapConfiguration() {
  const auto defaults = LoadConfigText("", "side_collision_default.conf");
  Expect(defaults.classified_risk.side_squeeze.warning_gap_m == 0.90,
         "warning_gap (Path D ContourGap + Path E SideGapM) defaults to 0.90");
  Expect(defaults.classified_risk.side_squeeze.presence_max_gap_m == 1.5,
         "presence_max_gap (A/B ContourGap) defaults to 1.5");
  Expect(defaults.classified_risk.side_squeeze.not_past_front_ttc_coll_sec == 0.6,
         "not-past-front collision TTC defaults to 0.6 seconds when omitted");
  const auto config = LoadConfigText(
      "classified_risk.side_squeeze.warning_gap_m = 1.5\n"
      "classified_risk.side_squeeze.presence_max_gap_m = 1.2\n"
      "classified_risk.side_squeeze.not_past_front_ttc_coll_sec = 0.25\n",
      "side_collision_gap.conf");
  Expect(config.classified_risk.side_squeeze.warning_gap_m == 1.5,
         "warning_gap configuration is loaded");
  Expect(config.classified_risk.side_squeeze.presence_max_gap_m == 1.2,
         "presence_max_gap configuration is loaded");
  Expect(config.classified_risk.side_squeeze.not_past_front_ttc_coll_sec == 0.25,
         "not-past-front collision TTC configuration is loaded");
  // Deprecated key must still parse (ignored) so older conf files load.
  const auto legacy = LoadConfigText(
      "classified_risk.side_squeeze.side_coll_max_gap_m = 1.5\n",
      "side_collision_gap_legacy.conf");
  Expect(legacy.classified_risk.side_squeeze.warning_gap_m == 0.90,
         "legacy side_coll_max_gap_m is ignored; warning_gap stays default");
}

void TestObstacleHistoryConfiguration() {
  Expect(SafetyGuardianConfig{}.prediction_obstacle_processing
                 .fitted_min_speed_mps == 1.0,
         "history direction speed threshold defaults to one meter per second");
  const auto config = LoadConfigText(
      "prediction_obstacle_processing.fitted_min_speed_mps = 1.2\n"
      "prediction_obstacle_processing.risk_triggered_frenet_fit_enabled = false\n"
      "prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec = 0.75\n"
      "prediction_obstacle_processing.history_static_speed_mps = 0.1\n"
      "prediction_obstacle_processing.history_moving_speed_mps = 0.4\n"
      "prediction_obstacle_processing.history_static_max_displacement_m = 0.4\n"
      "prediction_obstacle_processing.history_fit_residual_gate_m = 0.25\n"
      "prediction_obstacle_processing.history_max_sample_gap_sec = 0.4\n"
      "prediction_obstacle_processing.history_max_dimension_change_m = 0.4\n"
      "prediction_obstacle_processing.history_max_dimension_change_ratio = "
      "0.08\n"
      "prediction_obstacle_processing.history_pose_max_extrapolation_sec = "
      "0.08\n"
      "prediction_obstacle_processing.history_static_confirm_samples = 4\n"
      "prediction_obstacle_processing.history_moving_confirm_samples = 2\n",
      "history.conf");
  const auto& p = config.prediction_obstacle_processing;
  Expect(!p.risk_triggered_frenet_fit_enabled &&
             p.risk_triggered_frenet_fit_hold_sec == 0.75,
         "risk-triggered Frenet fit switch and hold interval are loaded");
  Expect(p.history_static_speed_mps == 0.1 &&
             p.history_moving_speed_mps == 0.4 &&
             p.history_static_confirm_samples == 4 &&
             p.history_moving_confirm_samples == 2 &&
             p.history_fit_residual_gate_m == 0.25 &&
             p.history_max_sample_gap_sec == 0.4 &&
             p.history_static_max_displacement_m == 0.4 &&
             p.history_pose_max_extrapolation_sec == 0.08,
         "history motion parameters load from conf");
  Expect(p.history_max_dimension_change_m == 0.4 &&
             p.fitted_min_speed_mps == 1.2 &&
             p.history_max_dimension_change_ratio == 0.08,
         "dimension quality parameters load from conf");
  const std::string path = "/tmp/control_permission_config_bad_history.conf";
  for (const auto& text :
       {"prediction_obstacle_processing.history_static_confirm_samples = 0\n",
        "prediction_obstacle_processing.fitted_min_speed_mps = -0.1\n",
        "prediction_obstacle_processing.fitted_min_speed_mps = nan\n",
        "prediction_obstacle_processing.fitted_min_speed_mps = inf\n",
        "prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec = -0.1\n",
        "prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec = nan\n",
        "prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec = inf\n",
        "prediction_obstacle_processing.history_moving_speed_mps = 0.1\n",
        "prediction_obstacle_processing.history_fit_residual_gate_m = 0\n",
        "prediction_obstacle_processing.history_window_sec = 0.1\n",
        "prediction_obstacle_processing.history_max_dimension_change_m = "
        "-0.1\n",
        "prediction_obstacle_processing.history_max_dimension_change_ratio = "
        "-0.1\n",
        "prediction_obstacle_processing.history_pose_max_extrapolation_sec = "
        "1\n"}) {
    {
      std::ofstream output(path);
      output << text;
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "invalid motion thresholds and history timing are rejected");
  }
  std::remove(path.c_str());
}

void TestObstacleDirectionConfiguration() {
  const auto fitted = LoadConfigText(
      "collision.obstacle_direction_source = fitted\n",
      "obstacle_fitted_direction.conf");
  Expect(fitted.prediction_obstacle_collision.obstacle_direction_source ==
             ObstacleDirectionSource::kFitted,
         "new configuration selects historical direction");
  const auto native = LoadConfigText(
      "collision.obstacle_direction_source = native\n",
      "obstacle_native_direction.conf");
  Expect(native.prediction_obstacle_collision.obstacle_direction_source ==
             ObstacleDirectionSource::kNative,
         "new configuration selects native direction");
  const auto kalman = LoadConfigText(
      "collision.obstacle_direction_source = kalman\n",
      "obstacle_kalman_direction.conf");
  Expect(kalman.prediction_obstacle_collision.obstacle_direction_source ==
             ObstacleDirectionSource::kKalman,
         "new configuration selects Kalman direction");
}

void TestNativeSpeedAccelerationConfiguration() {
  const auto defaults = LoadConfigText("", "native_speed_defaults.conf");
  Expect(defaults.prediction_obstacle_processing.speed_accel.jerk_std_mps3 == 2.0,
         "native speed acceleration defaults to smoother process noise");
  const auto configured = LoadConfigText(
      "prediction_obstacle_processing.speed_accel.jerk_std_mps3 = 4\n"
      "prediction_obstacle_processing.speed_accel.measurement_std_mps = 0.2\n"
      "prediction_obstacle_processing.speed_accel.innovation_soft_gate_sigma = 2.5\n",
      "native_speed_acceleration.conf");
  Expect(configured.prediction_obstacle_processing.speed_accel.jerk_std_mps3 == 4 &&
         configured.prediction_obstacle_processing.speed_accel.measurement_std_mps == 0.2 &&
         configured.prediction_obstacle_processing.speed_accel.innovation_soft_gate_sigma == 2.5,
         "native speed Kalman configuration loaded");
  const std::string path = "/tmp/invalid_native_speed_acceleration.conf";
  for (const char* parameter : {"jerk_std_mps3", "measurement_std_mps",
      "initial_accel_std_mps2", "accel_limit_mps2", "min_dt_sec", "max_gap_sec",
      "innovation_gate_sigma", "innovation_gate_mps", "innovation_soft_gate_sigma"}) {
    {
      std::ofstream output(path);
      output << "prediction_obstacle_processing.speed_accel." << parameter << " = 0\n";
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error),
           "invalid native speed Kalman parameter rejected");
  }
  std::remove(path.c_str());
}

void TestRoadDepartureWarningAndUpgradeMargins() {
  const auto defaults = LoadConfigText("", "road_departure_margin_defaults.conf");
  Expect(defaults.elka.max_active_sec == 0.0,
         "ELKA has no default elapsed-time limit");
  const auto legacy_timeout = LoadConfigText(
      "elka.max_active_sec = 5\n", "elka_legacy_timeout.conf");
  Expect(legacy_timeout.elka.max_active_sec == 5.0,
         "legacy timeout configuration remains readable without a runtime gate");
  Expect(defaults.planning_monitor.road_departure_margin_m == 0.15 &&
             defaults.planning_monitor.road_departure_occ_guardrail_margin_m == 0.6 &&
             defaults.planning_monitor.road_departure_upgrade_margin_m == 0.15 &&
             defaults.planning_monitor.road_departure_occ_guardrail_upgrade_margin_m == 0.15,
         "road departure warning and upgrade margins have independent defaults");
  const auto config = LoadConfigText(
      "planning_monitor.road_departure_margin_m = 0.4\n"
      "planning_monitor.road_departure_occ_guardrail_margin_m = 0.8\n"
      "planning_monitor.road_departure_upgrade_margin_m = 0.05\n"
      "planning_monitor.road_departure_occ_guardrail_upgrade_margin_m = 0\n",
      "road_departure_margins.conf");
  Expect(config.planning_monitor.road_departure_margin_m == 0.4 &&
             config.planning_monitor.road_departure_occ_guardrail_margin_m == 0.8 &&
             config.planning_monitor.road_departure_upgrade_margin_m == 0.05 &&
             config.planning_monitor.road_departure_occ_guardrail_upgrade_margin_m == 0.0,
         "all four road departure margins can be configured separately");
}

void TestOccupiedBoundaryBufferConfiguration() {
  Expect(SafetyGuardianConfig{}.lateral_escape.occupied_boundary_buffer_m == 1.0,
         "road boundary buffer defaults to 1m");
  Expect(SafetyGuardianConfig{}.lateral_escape
                 .occupied_boundary_closing_time_sec == 0.5,
         "dynamic boundary margin defaults to half a second");
  for (const char* value : {"0", "0.4", "1.0"}) {
    const auto config = LoadConfigText(
        std::string("lateral_escape.occupied_boundary_buffer_m = ") + value + "\n",
        "occupied_boundary_buffer.conf");
    Expect(config.lateral_escape.occupied_boundary_buffer_m == std::stod(value),
           "road boundary buffer is configurable, including zero");
    const auto dynamic = LoadConfigText(
        std::string("lateral_escape.occupied_boundary_closing_time_sec = ") +
            value + "\n",
        "occupied_boundary_closing.conf");
    Expect(dynamic.lateral_escape.occupied_boundary_closing_time_sec ==
               std::stod(value),
           "boundary closing time is configurable, including zero");
  }
  for (const char* value : {"-0.1", "nan", "inf", "bad"}) {
    const std::string path = "/tmp/sg_boundary_closing_invalid.conf";
    {
      std::ofstream out(path);
      out << "lateral_escape.occupied_boundary_closing_time_sec = " << value
          << "\n";
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "invalid boundary closing time is rejected");
    std::remove(path.c_str());
  }
}

void TestNoBoundarySideDomainConfiguration() {
  const auto defaults = LoadConfigText("", "no_boundary_side_default.conf");
  Expect(defaults.lateral_escape.no_boundary_side_domain_m == 4.0,
         "no-boundary side domain keeps the current four-metre default");
  for (const char* value : {"0.5", "2.0", "4.0", "8.0"}) {
    const auto config = LoadConfigText(
        std::string("lateral_escape.no_boundary_side_domain_m = ") + value +
            "\n",
        "no_boundary_side_domain.conf");
    Expect(config.lateral_escape.no_boundary_side_domain_m == std::stod(value),
           "no-boundary side domain is configurable");
  }
  const std::string path = "/tmp/sg_no_boundary_side_domain_invalid.conf";
  for (const char* value : {"0", "-0.1", "nan", "inf", "bad"}) {
    {
      std::ofstream out(path);
      out << "lateral_escape.no_boundary_side_domain_m = " << value << "\n";
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "no-boundary side domain must be finite and positive");
  }
  std::remove(path.c_str());
}

void TestVirtualBoundaryExtensionConfiguration() {
  Expect(SafetyGuardianConfig{}.lateral_escape.virtual_boundary_extension_m ==
             1.0,
         "virtual boundary extension defaults to one metre");
  for (const char* value : {"0", "0.4", "1.0", "2.5"}) {
    const auto config = LoadConfigText(
        std::string("lateral_escape.virtual_boundary_extension_m = ") + value +
            "\n",
        "virtual_boundary_extension.conf");
    Expect(config.lateral_escape.virtual_boundary_extension_m ==
               std::stod(value),
           "virtual boundary extension is configurable, including zero");
  }
  const std::string path = "/tmp/sg_virtual_boundary_extension_invalid.conf";
  for (const char* value : {"-0.1", "nan", "inf", "bad"}) {
    {
      std::ofstream out(path);
      out << "lateral_escape.virtual_boundary_extension_m = " << value << "\n";
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "invalid virtual boundary extension is rejected");
  }
  std::remove(path.c_str());
}

void TestPastLeadDecelConfiguration() {
  const auto defaults = LoadConfigText("", "past_lead_default.conf");
  Expect(defaults.ego_region_map.front_driving_clamp_to_lead &&
             defaults.classified_risk.front_vehicle_collision
                     .past_lead_decel_mps2 == 4.0 &&
             defaults.classified_risk.front_vru_collision
                     .past_lead_decel_mps2 == 4.0,
         "past-lead threshold defaults to four with legacy clamp enabled");
  const auto config = LoadConfigText(
      "ego_region_map.front_driving_clamp_to_lead = false\n"
      "classified_risk.front_vehicle_collision.past_lead_decel_mps2 = 4.5\n"
      "classified_risk.front_vru_collision.past_lead_decel_mps2 = 4.6\n",
      "past_lead.conf");
  Expect(!config.ego_region_map.front_driving_clamp_to_lead &&
             config.classified_risk.front_vehicle_collision
                     .past_lead_decel_mps2 == 4.5 &&
             config.classified_risk.front_vru_collision.past_lead_decel_mps2 ==
                 4.6,
         "past-lead required-decel upgrade threshold is configurable");
  const std::string path = "/tmp/sg_invalid_past_lead.conf";
  for (const char* key :
       {"classified_risk.front_vehicle_collision.past_lead_decel_mps2",
        "classified_risk.front_vru_collision.past_lead_decel_mps2"}) {
    for (const char* value : {"0", "-1", "nan", "inf"}) {
      {
        std::ofstream out(path);
        out << key << " = " << value << '\n';
      }
      SafetyGuardianConfig invalid;
      std::string error;
      Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
             "invalid past-lead threshold is rejected");
    }
  }
  std::remove(path.c_str());
  SafetyGuardianConfig invalid;
  invalid.classified_risk.front_vehicle_collision.past_lead_decel_mps2 = 0.0;
  std::string error;
  Expect(!LoadSafetyGuardianConfig("", &invalid, &error) && !error.empty(),
         "in-memory config validation rejects invalid past-lead threshold");
}

void TestMildBrakeConfiguration() {
  const auto config = LoadConfigText(
      "lon_brake.mild_brake_speed_advantage_mps = 1.75\n"
      "lon_brake.mild_brake_preview_time_sec = 2.5\n",
      "mild_brake.conf");
  Expect(config.lon_brake.mild_brake_speed_advantage_mps == 1.75 &&
             config.lon_brake.mild_brake_preview_time_sec == 2.5,
         "mild brake thresholds are configurable");
  const std::string path = "/tmp/sg_invalid_mild_brake.conf";
  for (const char* text : {
           "lon_brake.mild_brake_speed_advantage_mps = -1\n",
           "lon_brake.mild_brake_speed_advantage_mps = nan\n",
           "lon_brake.mild_brake_preview_time_sec = 0\n",
           "lon_brake.mild_brake_preview_time_sec = -1\n",
           "lon_brake.mild_brake_preview_time_sec = inf\n"}) {
    {
      std::ofstream out(path);
      out << text;
    }
    SafetyGuardianConfig invalid;
    std::string error;
    Expect(!LoadSafetyGuardianConfig(path, &invalid, &error) && !error.empty(),
           "invalid mild brake thresholds are rejected");
  }
  std::remove(path.c_str());
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(control_permission_config_unit_test, TestPastLeadDecelConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestPastLeadDecelConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestLegacyCompatibilityAndNewKeyPrecedence) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestLegacyCompatibilityAndNewKeyPrecedence();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestMildBrakeConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestMildBrakeConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestRiskConfirmationConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestRiskConfirmationConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestSideCollisionGapConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestSideCollisionGapConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestObstacleHistoryConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestObstacleHistoryConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestObstacleDirectionConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestObstacleDirectionConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestNativeSpeedAccelerationConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestNativeSpeedAccelerationConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestOccupiedBoundaryBufferConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestOccupiedBoundaryBufferConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestNoBoundarySideDomainConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestNoBoundarySideDomainConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestVirtualBoundaryExtensionConfiguration) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestVirtualBoundaryExtensionConfiguration();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(control_permission_config_unit_test, TestRoadDepartureWarningAndUpgradeMargins) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestRoadDepartureWarningAndUpgradeMargins();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

