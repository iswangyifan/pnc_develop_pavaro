/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_SWITCH_TIMING_H_
#define MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_SWITCH_TIMING_H_

#include <cmath>
#include <cstdlib>
#include <string>
#include "localization_msgs/proto/LocalizeOutput.pb.h"

namespace deepway {
namespace simulator {
inline constexpr char kModelLocalizationTopic[] = "/safety_sim/localization/output";
inline constexpr char kHybridLiveControlSource[] = "safety_close.hybrid_live_control";
inline constexpr char kHybridGuardianControlSource[] = "safety_close.hybrid_guardian_control";
inline constexpr char kGuardianControlSource[] = "safety_close.guardian_control";

inline std::string SafetyCloseRunId() {
  const char* value = std::getenv("SAFETY_CLOSE_RUN_ID");
  if (value == nullptr) return "";
  const std::string id(value);
  return id.find_first_not_of("0123456789abcdef-") == std::string::npos ? id : "";
}

inline bool HasUsableResetPose(const localization_msgs::msg::LocalizeOutput& msg) {
  if (!msg.has_local_localize_result()) return false;
  const auto& pose = msg.local_localize_result();
  return pose.has_position() && pose.has_euler_ypr() &&
         std::isfinite(pose.position().x()) && std::isfinite(pose.position().y()) &&
         std::isfinite(pose.euler_ypr().x()) &&
         std::isfinite(pose.velocity_in_vehicle().x()) &&
         std::isfinite(pose.linear_acceleration_in_vehicle().x());
}

inline double ReplayLocalizationTime(
    const localization_msgs::msg::LocalizeOutput& msg) {
  // Older bags leave utc_time_sec and sys_time_us unset, but carry bag UTC in
  // common_header. Never compare an unset zero field with a scheduled epoch.
  for (const double value : {msg.utc_time_sec(),
                             msg.common_header().timestamp_sec(),
                             static_cast<double>(msg.sys_time_us()) / 1e6}) {
    // Reject boot-relative clocks. They must not take precedence over UTC.
    if (std::isfinite(value) && value >= 946684800.0 && value < 4102444800.0) {
      return value;
    }
  }
  return 0.0;
}
}  // namespace simulator
}  // namespace deepway
#endif
