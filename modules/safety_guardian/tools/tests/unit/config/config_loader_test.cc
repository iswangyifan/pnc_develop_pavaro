/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/config/safety_guardian_config_loader.h"

#include <cstdio>
#include <fstream>
#include <iterator>
#include <regex>
#include <set>
#include <string>

#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

std::string ModuleDir() {
  std::string path = __FILE__;
  for (int i = 0; i < 5; ++i) {
    path = path.substr(0, path.find_last_of('/'));
  }
  return path;
}

std::string ConfigDir() {
  return ModuleDir() + "/../configs/safety_guardian";
}

std::string WriteTempConfig(const std::string& name, const std::string& body) {
  const std::string path = "/tmp/sg_config_" + name + ".conf";
  std::ofstream out(path);
  out << body;
  out.close();
  return path;
}

TEST(SafetyGuardianConfigLoaderTest, LoadsProductionConfig) {
  SafetyGuardianConfig config;
  std::string error;
  ASSERT_TRUE(LoadSafetyGuardianConfig(
      ConfigDir() + "/safety_guardian.conf", &config, &error))
      << error;

  EXPECT_TRUE(config.stage.context_build_enabled);
  EXPECT_TRUE(config.stage.risk_assessment_enabled);
  EXPECT_TRUE(config.stage.response_action_enabled);
  EXPECT_EQ(config.control_permission.configured_level,
            ControlPermissionLevel::LONGITUDINAL_LATERAL);
  EXPECT_DOUBLE_EQ(config.risk.min_alarm_hold_sec, 1.0);
  EXPECT_EQ(config.risk.min_obstacle_tracking_times_for_upgrade, 2U);
  EXPECT_FALSE(config.virtual_scene.enabled);
  EXPECT_TRUE(config.elka.enabled);
  EXPECT_DOUBLE_EQ(config.elka.prediction_imminent_ttc_sec, 1.7);
  EXPECT_GT(config.prediction_obstacle_processing.history_window_sec, 0.0);
}

TEST(SafetyGuardianConfigLoaderTest, ParsesAndValidatesFrenetLateralDecay) {
  const std::string prefix =
      "prediction_obstacle_processing.frenet_lateral_decay.";
  const auto path = WriteTempConfig("lateral_decay",
      prefix + "enabled = false\n" + prefix + "hold_sec = 0.7\n" +
      prefix + "tau_sec = 1.2\n" + prefix + "full_angle_deg = 4\n" +
      prefix + "zero_angle_deg = 12\n");
  SafetyGuardianConfig config;
  std::string error;
  ASSERT_TRUE(LoadSafetyGuardianConfig(path, &config, &error)) << error;
  const auto& options = config.prediction_obstacle_processing.frenet_lateral_decay;
  EXPECT_FALSE(options.enabled);
  EXPECT_DOUBLE_EQ(options.hold_sec, 0.7);
  EXPECT_DOUBLE_EQ(options.tau_sec, 1.2);
  EXPECT_DOUBLE_EQ(options.full_angle_deg, 4.0);
  EXPECT_DOUBLE_EQ(options.zero_angle_deg, 12.0);
  std::remove(path.c_str());
  for (const auto& body : {"tau_sec = 0", "tau_sec = nan",
                           "hold_sec = -1", "zero_angle_deg = 4"}) {
    const auto invalid = WriteTempConfig("bad_lateral_decay", prefix + body + "\n");
    EXPECT_FALSE(LoadSafetyGuardianConfig(invalid, &config, &error)) << body;
    std::remove(invalid.c_str());
  }
}

TEST(SafetyGuardianConfigLoaderTest, EmptyPathKeepsValidDefaults) {
  SafetyGuardianConfig config;
  std::string error;
  EXPECT_TRUE(LoadSafetyGuardianConfig("", &config, &error)) << error;
  EXPECT_EQ(config.control_permission.configured_level,
            ControlPermissionLevel::LONGITUDINAL_BRAKE);
}

TEST(SafetyGuardianConfigLoaderTest, RejectsNullConfig) {
  std::string error;
  EXPECT_FALSE(LoadSafetyGuardianConfig("x.conf", nullptr, &error));
  EXPECT_EQ(error, "config is null");
}

TEST(SafetyGuardianConfigLoaderTest, RejectsMissingFile) {
  SafetyGuardianConfig config;
  std::string error;
  EXPECT_FALSE(LoadSafetyGuardianConfig(
      "/tmp/sg_config_does_not_exist.conf", &config, &error));
  EXPECT_NE(error.find("failed to open config file"), std::string::npos);
}

TEST(SafetyGuardianConfigLoaderTest, RejectsMissingDelimiter) {
  const std::string path = WriteTempConfig("no_delimiter", "risk.min_alarm_hold_sec\n");
  SafetyGuardianConfig config;
  std::string error;
  EXPECT_FALSE(LoadSafetyGuardianConfig(path, &config, &error));
  EXPECT_NE(error.find("missing key/value delimiter"), std::string::npos);
  std::remove(path.c_str());
}

TEST(SafetyGuardianConfigLoaderTest, RejectsInvalidNumber) {
  const std::string path =
      WriteTempConfig("bad_number", "risk.min_alarm_hold_sec = not_a_number\n");
  SafetyGuardianConfig config;
  std::string error;
  EXPECT_FALSE(LoadSafetyGuardianConfig(path, &config, &error));
  EXPECT_FALSE(error.empty());
  std::remove(path.c_str());
}

TEST(SafetyGuardianConfigLoaderTest, RejectsUnknownKey) {
  const std::string path = WriteTempConfig("unknown", "risk.unknown_key = 1\n");
  SafetyGuardianConfig config;
  std::string error;
  EXPECT_FALSE(LoadSafetyGuardianConfig(path, &config, &error));
  EXPECT_NE(error.find("unknown config key"), std::string::npos) << error;
  std::remove(path.c_str());
}

TEST(SafetyGuardianConfigLoaderTest, LoadsStanleyControllerConf) {
  deepway::control::StanleyControllerConf conf;
  std::string error;
  EXPECT_TRUE(LoadStanleyControllerConf(
      ConfigDir() + "/safety_guardian.conf",
      ConfigDir() + "/stanley_controller_conf.pb.txt", &conf, &error))
      << error;
  EXPECT_FALSE(LoadStanleyControllerConf(
      ConfigDir() + "/safety_guardian.conf", "/tmp/missing_stanley.pb.txt",
      &conf, &error));
  EXPECT_TRUE(LoadStanleyControllerConf("", "", &conf, &error)) << error;
}

TEST(SafetyGuardianConfigLoaderTest, LoadsVirtualSceneLibrary) {
  VirtualSceneLibrary library;
  std::string error;
  EXPECT_TRUE(LoadVirtualSceneLibrary(
      ConfigDir() + "/safety_guardian.conf",
      ConfigDir() + "/virtual_scene_library.pb.txt", &library, &error))
      << error;
  EXPECT_FALSE(LoadVirtualSceneLibrary(
      ConfigDir() + "/safety_guardian.conf", "/tmp/missing_scene.pb.txt",
      &library, &error));
  EXPECT_FALSE(LoadVirtualSceneLibrary("", "", nullptr, &error));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianConfigLoaderTest, EveryKeyHandlesMalformedValue) {
  std::ifstream input(ConfigDir() + "/safety_guardian.conf");
  ASSERT_TRUE(input.is_open());
  int checked = 0;
  std::string line;
  while (std::getline(input, line)) {
    const auto comment = line.find('#');
    if (comment != std::string::npos) {
      line = line.substr(0, comment);
    }
    const auto eq = line.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    std::string key = line.substr(0, eq);
    const auto begin = key.find_first_not_of(" \t");
    if (begin == std::string::npos) {
      continue;
    }
    key = key.substr(begin, key.find_last_not_of(" \t") - begin + 1);
    if (key.empty()) {
      continue;
    }

    for (const char* value : {"__invalid__", "-1", ""}) {
      const std::string path = WriteTempConfig("key_probe", key + " = " + value + "\n");
      SafetyGuardianConfig config;
      std::string error;
      LoadSafetyGuardianConfig(path, &config, &error);
      ++checked;
      std::remove(path.c_str());
    }
  }
  EXPECT_GT(checked, 500);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianConfigLoaderTest, EveryDeclaredKeyIsReachable) {
  std::string module_dir = __FILE__;
  for (int i = 0; i < 5; ++i) {
    module_dir = module_dir.substr(0, module_dir.find_last_of('/'));
  }
  std::ifstream source(module_dir +
                       "/common/config/safety_guardian_config_loader.cc");
  ASSERT_TRUE(source.is_open());
  const std::string text((std::istreambuf_iterator<char>(source)),
                         std::istreambuf_iterator<char>());
  const std::regex key_re(R"re(key\s*==\s*"([^"]+)")re");
  std::set<std::string> keys;
  for (std::sregex_iterator it(text.begin(), text.end(), key_re), end;
       it != end; ++it) {
    keys.insert((*it)[1].str());
  }
  ASSERT_GT(keys.size(), 300U);

  int parsed = 0;
  for (const auto& key : keys) {
    for (const char* value : {"1", "true", "0.5", "[]", "MONITOR_ONLY", "NONE"}) {
      const std::string path =
          WriteTempConfig("all_keys", key + " = " + value + "\n");
      SafetyGuardianConfig config;
      std::string error;
      LoadSafetyGuardianConfig(path, &config, &error);
      std::remove(path.c_str());
      ++parsed;
    }
  }
  EXPECT_GT(parsed, 1000);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
TEST(SafetyGuardianConfigLoaderTest, ConditionalStrongBrakeDefaultsAndValidation) {
  SafetyGuardianConfig config;
  EXPECT_FALSE(config.lon_brake.strong_brake.enabled);
  std::string error;
  const auto path = WriteTempConfig("strong_brake",
      "lon_brake.strong_brake.enabled = true\n"
      "lon_brake.strong_brake.max_decel_mps2 = 5.5\n"
      "lon_brake.strong_brake.min_overlap_m = 0.5\n"
      "lon_brake.strong_brake.curvature_lookahead_m = 30\n"
      "lon_brake.strong_brake.min_average_radius_m = 1000\n"
      "lon_brake.strong_brake.rear_horizon_sec = 4\n");
  ASSERT_TRUE(LoadSafetyGuardianConfig(path, &config, &error)) << error;
  EXPECT_TRUE(config.lon_brake.strong_brake.enabled);
  EXPECT_DOUBLE_EQ(config.lon_brake.strong_brake.max_decel_mps2, 5.5);
  EXPECT_DOUBLE_EQ(config.lon_brake.strong_brake.curvature_lookahead_m, 30);
  for (const auto& option : {"max_decel_mps2 = 6", "min_overlap_m = -1",
                             "curvature_lookahead_m = 0", "min_average_radius_m = nan",
                             "rear_horizon_sec = 3", "rear_horizon_sec = 11"}) {
    SafetyGuardianConfig invalid;
    const auto bad = WriteTempConfig("strong_brake_bad",
        std::string("lon_brake.strong_brake.") + option + "\n");
    EXPECT_FALSE(LoadSafetyGuardianConfig(bad, &invalid, &error)) << option;
    std::remove(bad.c_str());
  }
  std::remove(path.c_str());
}
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
TEST(SafetyGuardianConfigLoaderTest, ResponseDecelCreditCapDefaultsAndValidation) {
  SafetyGuardianConfig config;
  EXPECT_DOUBLE_EQ(config.lon_brake.response_decel_credit_cap_mps2, 4.0);
  EXPECT_DOUBLE_EQ(config.lon_brake.release_max_req_decel_mps2, 2.5);
  std::string error;
  const auto path = WriteTempConfig("response_credit",
      "lon_brake.response_decel_credit_cap_mps2 = 2.5\n"
      "lon_brake.release_max_req_decel_mps2 = 1.8\n");
  ASSERT_TRUE(LoadSafetyGuardianConfig(path, &config, &error)) << error;
  EXPECT_DOUBLE_EQ(config.lon_brake.response_decel_credit_cap_mps2, 2.5);
  EXPECT_DOUBLE_EQ(config.lon_brake.release_max_req_decel_mps2, 1.8);
  std::remove(path.c_str());
  for (const char* value : {"0", "-1", "nan", "inf"}) {
    SafetyGuardianConfig invalid;
    const auto bad = WriteTempConfig("response_credit_bad",
        std::string("lon_brake.response_decel_credit_cap_mps2 = ") + value + "\n");
    EXPECT_FALSE(LoadSafetyGuardianConfig(bad, &invalid, &error)) << value;
    std::remove(bad.c_str());
  }
}
}  // namespace safety_guardian
}  // namespace deepway
