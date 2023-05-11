/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_UTIL_UTIL_H_
#define COMMON_UTIL_UTIL_H_

#include "truck_state.pb.h"

namespace deepway {
namespace pnc {

bool IsTruckStateValid(const TruckState& truck_state) {
  const auto& tractor_state = truck_state.tractor_state();
  if (std::isnan(tractor_state.x()) || std::isnan(tractor_state.y()) ||
      std::isnan(tractor_state.z()) || std::isnan(tractor_state.heading()) ||
      std::isnan(tractor_state.kappa()) ||
      std::isnan(tractor_state.linear_velocity()) ||
      std::isnan(tractor_state.linear_acceleration()) ||
      std::isnan(tractor_state.center_x()) ||
      std::isnan(tractor_state.center_y())) {
    return false;
  }

  if (truck_state.trailer_state_valid()) {
    const auto& trailer_state = truck_state.trailer_state();
    if (std::isnan(trailer_state.x()) || std::isnan(trailer_state.y()) ||
        std::isnan(trailer_state.z()) || std::isnan(trailer_state.heading()) ||
        std::isnan(trailer_state.center_x()) ||
        std::isnan(trailer_state.center_y())) {
      return false;
    }
  }
  return true;
}

} // namespace pnc 
} // namespace deepway

#endif // COMMON_UTIL_UTIL_H_