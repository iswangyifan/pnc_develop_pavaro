/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/cybernetics/system_model.h"

#include <iostream>

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

SystemModel::SystemModel() {}

void SystemModel::init_model(const ModelFunction &state_model,
                             const ModelFunction &output_model) {
  _state_model = state_model;
  _output_model = output_model;
}

void SystemModel::init_model(const StateSpace &state_space) {
  MatType A = state_space.A;
  MatType B = state_space.B;
  MatType C = state_space.C;
  MatType D = state_space.D;

  size_t dim_states = A.rows();
  size_t dim_input = B.cols();
  size_t dim_output = C.rows();
  if (!(dim_states > 0 && dim_input > 0 && dim_output > 0)) {
    AERROR << "state num less than zero!";
  };
  if (!((unsigned int)A.rows() == dim_states &&
        (unsigned int)A.cols() == dim_states &&
        (unsigned int)B.rows() == dim_states &&
        (unsigned int)B.cols() == dim_input)) {
    AERROR << "state num not equal to state matrix !";
  };
  if (!((unsigned int)C.rows() == dim_output &&
        (unsigned int)C.cols() == dim_states &&
        (unsigned int)D.rows() == dim_output &&
        (unsigned int)D.cols() == dim_input)) {
    AERROR << "output num not equal to state matrix!";
  };

  auto state_model =
      std::bind(SystemModel::ss_state_output_function, std::placeholders::_1,
                std::placeholders::_2, A, B);
  auto output_model =
      std::bind(&SystemModel::ss_state_output_function, std::placeholders::_1,
                std::placeholders::_2, C, D);
  init_model(state_model, output_model);
  init_states(VecType::Zero(dim_states));
}

void SystemModel::init_states(const VecType &states) { _states = states; }

void SystemModel::reset_to_zero_states() { _states = 0.0 * _states; }

void SystemModel::set_boundary(const Boundary &boundary) {
  _boundary = boundary;
}

const VecType &SystemModel::do_step(const VecType &input, double step) {
  cal_output(input);
  if (nullptr != _state_model) {
    update_states(input, step);
  }
  return _output;
}

const VecType &SystemModel::cal_output(const VecType &input) {
  if (nullptr == _output_model) {
    AERROR << "Output model is not initialized!";
  }
  if (nullptr != _state_model && _states.size() == 0) {
    AERROR << "States are not initialized!";
  }
  _output = _output_model(_states, input);
  _output = constrain_in_boundary(_output, _boundary.lower_output,
                                  _boundary.upper_output);
  return _output;
}

const VecType &SystemModel::get_states() const { return _states; }

const VecType &SystemModel::get_output() const { return _output; }

const Boundary &SystemModel::get_boundary() const { return _boundary; }

VecType SystemModel::constrain_in_boundary(const VecType &variables,
                                           const VecType &lower_variables,
                                           const VecType &upper_variables) {
  VecType constrained_variables = variables;
  if (lower_variables.size() == constrained_variables.size()) {
    constrained_variables = constrained_variables.cwiseMax(lower_variables);
  }
  if (upper_variables.size() == constrained_variables.size()) {
    constrained_variables = constrained_variables.cwiseMin(upper_variables);
  }
  return constrained_variables;
}

VecType SystemModel::ss_state_output_function(const VecType &x,
                                              const VecType &u,
                                              const MatType &A,
                                              const MatType &B) {
  return A * x + B * u;
}

}  // namespace pnc
}  // namespace deepway
