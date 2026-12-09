/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/agent.h"

#include <algorithm>

namespace deepway {
namespace simulator {

std::string AgentTypeName(AgentType type) {
  switch (type) {
    case AgentType::CAR:        return "car";
    case AgentType::TRUCK:      return "truck";
    case AgentType::PEDESTRIAN: return "pedestrian";
    case AgentType::BICYCLE:    return "bicycle";
    case AgentType::STATIC:     return "static";
    default:                    return "unknown";
  }
}

AgentType AgentTypeFromString(const std::string& name) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
  if (lower == "car")        return AgentType::CAR;
  if (lower == "truck")      return AgentType::TRUCK;
  if (lower == "pedestrian" || lower == "people") return AgentType::PEDESTRIAN;
  if (lower == "bicycle")    return AgentType::BICYCLE;
  if (lower == "static")     return AgentType::STATIC;
  return AgentType::UNKNOWN;
}

AgentPathType AgentPathTypeFromString(const std::string& name) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
  if (lower == "line") return AgentPathType::LINE;
  return AgentPathType::LANE;
}

}  // namespace simulator
}  // namespace deepway
