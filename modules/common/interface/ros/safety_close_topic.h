/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef MODULES_COMMON_INTERFACE_ROS_SAFETY_CLOSE_TOPIC_H_
#define MODULES_COMMON_INTERFACE_ROS_SAFETY_CLOSE_TOPIC_H_

#include <cstdlib>
#include <string>

namespace deepway {
namespace pnc {

inline std::string SafetyClosePncTopic(const std::string& topic) {
  return "/safety_close/selected" + topic;
}

// Set only by the closed-loop launcher. Ordinary runs and full simulation use
// the original topics; planning/control never need to know about this gateway.
inline std::string SafetyClosePncInputTopic(const std::string& topic) {
  const char* mode = std::getenv("SAFETY_CLOSE_MODE");
  if (mode != nullptr && std::string(mode) == "hybrid" &&
      (topic == "/pnc/planning" || topic == "/pnc/ref_lines" ||
       topic == "/pnc/control")) {
    return SafetyClosePncTopic(topic);
  }
  return topic;
}

}  // namespace pnc
}  // namespace deepway

#endif  // MODULES_COMMON_INTERFACE_ROS_SAFETY_CLOSE_TOPIC_H_
