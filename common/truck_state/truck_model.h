/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_TRUCK_STATE_TRUCK_MODEL_H_
#define COMMON_TRUCK_STATE_TRUCK_MODEL_H_

#include "truck_state.pb.h"

namespace deepway {
namespace pnc {

class TruckModel {
 public:
  TruckModel() = delete;

  static TruckState Predict(
      const double predicted_time_horizon,
      const TruckState& current_truck_state);
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_TRUCK_STATE_TRUCK_MODEL_H_
