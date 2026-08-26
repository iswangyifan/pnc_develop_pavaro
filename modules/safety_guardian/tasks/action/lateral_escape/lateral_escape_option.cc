/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_option.h"

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace deepway {
namespace safety_guardian {

std::string LateralEscapeDirectionName(int direction_sign) {
  return direction_sign > 0 ? "LEFT" : "RIGHT";
}

std::string LateralEscapeCandidateId(int direction_sign,
                                     double lateral_shift_m) {
  std::ostringstream oss;
  oss << LateralEscapeDirectionName(direction_sign) << ":" << std::fixed
      << std::setprecision(2) << std::max(0.0, lateral_shift_m);
  return oss.str();
}

}  // namespace safety_guardian
}  // namespace deepway

