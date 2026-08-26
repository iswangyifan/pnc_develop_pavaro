/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SELECTOR_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SELECTOR_H_

#include "tasks/action/lateral_escape/lateral_escape_option.h"
#include "common/config/safety_guardian_config.h"

namespace deepway {
namespace safety_guardian {

bool IsBetterLateralEscapeOption(const LateralEscapeOption& candidate,
                                 const LateralEscapeOption& selected);

LateralEscapeOption SelectLateralEscapeOption(
    const LateralEscapeOption& left,
    const LateralEscapeOption& right,
    const LateralEscapeConfig& config);

void FillLateralEscapeSideDebug(const LateralEscapeOption& option,
                                LateralEscapeSideDebug* debug);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SELECTOR_H_
