/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_BUILDER_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_BUILDER_H_

#include "common/debug/debug_frame.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "common/config/safety_guardian_config.h"

namespace deepway {
namespace safety_guardian {

SafetyGuardianDebugFrame BuildSafetyGuardianDebugFrame(
    uint64_t frame_index, const Frame& processing_frame,
    const SafetyGuardianConfig& config, const GuardianOutput& output);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_BUILDER_H_
