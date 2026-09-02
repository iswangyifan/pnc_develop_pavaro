/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

#include "common/config/safety_guardian_config_loader.h"

#include "common/permission/control_permission.h"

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

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestLegacyCompatibilityAndNewKeyPrecedence();
  if (deepway::safety_guardian::failures != 0) {
    return 1;
  }
  std::cout << "control permission config tests passed." << std::endl;
  return 0;
}
