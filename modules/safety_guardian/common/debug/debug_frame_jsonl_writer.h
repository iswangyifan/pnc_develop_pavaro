/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_JSONL_WRITER_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_JSONL_WRITER_H_

#include <ostream>
#include <string>

#include "common/debug/debug_frame.h"

namespace deepway {
namespace safety_guardian {

std::string RiskSeverityToString(RiskSeverity severity);
std::string RiskTypeToString(RiskType type);
std::string CollisionEventSourceToString(CollisionEventSource source);
std::string RiskDirectionToString(RiskDirection direction);
std::string LateralNotActionToString(LateralNotAction action);
std::string LonNotActionToString(LonNotAction action);
std::string DebugFrameToJson(const SafetyGuardianDebugFrame& frame);
void WriteDebugFrameJsonl(const SafetyGuardianDebugFrame& frame,
                          std::ostream* output);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_JSONL_WRITER_H_
