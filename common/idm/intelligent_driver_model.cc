/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/idm/intelligent_driver_model.h"

#include <algorithm>
#include <cmath>

namespace {
const double kEpsilon = 1.0e-6;
}  // namespace

namespace deepway {
namespace pnc {

bool IntelligentDriverModel::GetIdmDesiredAcceleration(
    const IDMParam& param,
    const IDMState& cur_state,
    double* const acc) {
  double s_star =
      param.kMinimumSpacing +
      std::fmax(
          0.0, cur_state.v * param.kDesiredHeadwayTime +
                   cur_state.v * (cur_state.v - cur_state.v_front) /
                       (2.0 * std::sqrt(param.kAcceleration *
                                        param.kComfortableBrakingDeceleration) +
                        kEpsilon));

  double s_alpha =
      std::fmax(0.0, cur_state.s_front - cur_state.s);

  *acc = param.kAcceleration *
         (1.0 -
          std::pow(cur_state.v / (param.kDesiredVelocity + kEpsilon),
                   param.kExponent) -
          std::pow(s_star / s_alpha, 2));
  return true;
}

bool IntelligentDriverModel::GetIIdmDesiredAcceleration(
    const IDMParam& param,
    const IDMState& cur_state,
    double* const acc) {

  double a_free = 0.0;
  if (cur_state.v <= param.kDesiredVelocity) {
    a_free = param.kAcceleration *
             (1 - std::pow(cur_state.v / (param.kDesiredVelocity + kEpsilon),
                           param.kExponent));
  } else {
    a_free =
        -param.kComfortableBrakingDeceleration *
        (1 - std::pow(param.kDesiredVelocity / (cur_state.v + kEpsilon),
                      param.kAcceleration * param.kExponent /
                          (param.kComfortableBrakingDeceleration + kEpsilon)));
  }

  double s_alpha =
      std::fmax(0.0, cur_state.s_front - cur_state.s);
  double s_star = param.kMinimumSpacing +
      std::fmax(
          0.0, cur_state.v * param.kDesiredHeadwayTime +
                   cur_state.v * (cur_state.v - cur_state.v_front) /
                       (2.0 * std::sqrt(param.kAcceleration *
                                        param.kComfortableBrakingDeceleration) +
                        kEpsilon));
  double z = s_star / (s_alpha + kEpsilon);
  double a_out =
      cur_state.v <= param.kDesiredVelocity
          ? (z >= 1.0
                 ? param.kAcceleration * (1 - pow(z, 2))
                 : a_free * (1 - pow(z, 2.0 * param.kAcceleration / a_free)))
          : (z >= 1.0 ? a_free + param.kAcceleration * (1 - pow(z, 2))
                      : a_free);
  a_out = std::fmax(std::fmin(param.kAcceleration, a_out),
                    -param.kHardBrakingDeceleration);
  *acc = a_out;
  return true;
}

bool IntelligentDriverModel::GetAccDesiredAcceleration(
    const IDMParam& param,
    const IDMState& cur_state,
    double* const acc) {

  double acc_iidm;
  GetIIdmDesiredAcceleration(param, cur_state, &acc_iidm);

  // ~ Here we simply use a constant dec, ego comfortable dec, as the acc of
  // ~ leading vehicle.
  double ds = std::fmax(0.0, cur_state.s_front - cur_state.s);
  double acc_cah =
      (cur_state.v * cur_state.v * -param.kComfortableBrakingDeceleration) /
      (cur_state.v_front * cur_state.v_front -
       2 * ds * -param.kComfortableBrakingDeceleration + kEpsilon);

  double coolness = 0.99;

  if (acc_iidm >= acc_cah) {
    *acc = acc_iidm;
  } else {
    *acc = (1 - coolness) * acc_iidm +
           coolness * (acc_cah -
                       param.kComfortableBrakingDeceleration *
                           std::tanh((acc_iidm - acc_cah) /
                                     (-param.kComfortableBrakingDeceleration + kEpsilon)));
  }
  return true;
}

}  // namespace pnc
}  // namespace deepway