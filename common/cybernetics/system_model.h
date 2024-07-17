/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_CYBERNETICS_SYSTEM_MODEL_H_
#define COMMON_CYBERNETICS_SYSTEM_MODEL_H_

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

namespace deepway {
namespace pnc {

typedef Eigen::VectorXd VecType;
typedef Eigen::MatrixXd MatType;

struct Boundary {
  VecType lower_states;
  VecType upper_states;
  VecType lower_diff_states;
  VecType upper_diff_states;
  VecType lower_output;
  VecType upper_output;
};

struct StateSpace {
  MatType A;
  MatType B;
  MatType C;
  MatType D;
};

struct TransferFunction {
  VecType numerator;
  VecType denominator;
};

class SystemModel {
 public:
  typedef std::function<VecType(const VecType &, const VecType &)>
      ModelFunction;  // dx = f(x, u); y = g(x, u)

  SystemModel();
  void init_model(const ModelFunction &state_model,
                  const ModelFunction &output_model);
  void init_model(const StateSpace &state_space);
  void init_states(const VecType &states);
  void reset_to_zero_states();
  void set_boundary(const Boundary &boundary);

  const VecType &do_step(const VecType &input, double step);
  const VecType &cal_output(const VecType &input);

  const VecType &get_states() const;
  const VecType &get_output() const;
  const Boundary &get_boundary() const;

 protected:
  virtual const VecType &update_states(const VecType &input, double step) = 0;
  VecType constrain_in_boundary(const VecType &variables,
                                const VecType &lower_variables,
                                const VecType &upper_variables);

  ModelFunction _state_model = nullptr;
  ModelFunction _output_model = nullptr;
  VecType _states;
  VecType _output;
  Boundary _boundary;

 private:
  static VecType ss_state_output_function(const VecType &x, const VecType &u,
                                          const MatType &A, const MatType &B);

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_CYBERNETICS_SYSTEM_MODEL_H_
