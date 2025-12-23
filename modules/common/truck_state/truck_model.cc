/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/truck_state/truck_model.h"

#include <cmath>

#include "common/truck_config/truck_config_provider.h" 
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

TruckState TruckModel::Predict(
    const double predicted_time_horizon,
    const TruckState& current_truck_state) {
  TruckState predicted_truck_state = current_truck_state;
  TruckConfig truck_config = TruckConfigProvider::GetConfig();
  double tractor_wb = truck_config.tractor_config().wheel_base();
  
  constexpr double kEpsilon = 1e-8;
  double dt = 0.01;
  double countdown_time = predicted_time_horizon;
  if (countdown_time < kEpsilon) {
    countdown_time = 0.1;
  }

  if (dt >= countdown_time) {
    dt = countdown_time;
  }

  double cur_x = current_truck_state.tractor_state().x();
  double cur_y = current_truck_state.tractor_state().y();
  double cur_z = current_truck_state.tractor_state().z();
  double cur_phi = current_truck_state.tractor_state().heading();
  double cur_v = current_truck_state.tractor_state().linear_velocity();
  double cur_steer = std::atan(current_truck_state.tractor_state().kappa() * tractor_wb);
  double cur_a = current_truck_state.tractor_state().linear_acceleration();
  double next_x = cur_x;
  double next_y = cur_y;
  double next_phi = cur_phi;
  double next_v = cur_v;

  
  bool finish_flag = false;
  
  while (countdown_time > kEpsilon && !finish_flag) {
    countdown_time -= dt;
    if (countdown_time < kEpsilon) {
      dt = countdown_time + dt;
      finish_flag = true;
    }
    next_x =
        cur_x + dt * (cur_v + 0.5 * dt * cur_a) *
                    std::cos(cur_phi + 0.5 * dt * cur_v * std::tan(cur_steer) /
                                           tractor_wb);
    next_y =
        cur_y + dt * (cur_v + 0.5 * dt * cur_a) *
                    std::sin(cur_phi + 0.5 * dt * cur_v * std::tan(cur_steer) /
                                           tractor_wb);
    next_phi = cur_phi + dt * (cur_v + 0.5 * dt * cur_a) * std::tan(cur_steer) /
                             tractor_wb;
    next_v = cur_v + dt * cur_a;
    cur_x = next_x;
    cur_y = next_y;
    cur_phi = next_phi;
    cur_v = next_v;
  }

  predicted_truck_state.mutable_tractor_state()->set_x(next_x);
  predicted_truck_state.mutable_tractor_state()->set_y(next_y);
  predicted_truck_state.mutable_tractor_state()->set_z(cur_z);
  predicted_truck_state.mutable_tractor_state()->set_heading(next_phi);
  predicted_truck_state.mutable_tractor_state()->set_kappa(current_truck_state.tractor_state().kappa());
  predicted_truck_state.mutable_tractor_state()->set_linear_velocity(next_v);
  predicted_truck_state.mutable_tractor_state()->set_linear_acceleration(
      current_truck_state.tractor_state().linear_acceleration());
  return predicted_truck_state;
}

} // namespace pnc
} // namespace deepway