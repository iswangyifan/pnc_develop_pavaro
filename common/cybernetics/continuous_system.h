/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_CYBERNETICS_CONTINUOUS_SYSTEM_MODEL_H_
#define COMMON_CYBERNETICS_CONTINUOUS_SYSTEM_MODEL_H_

#include "common/cybernetics/system_model.h"

namespace deepway {
namespace pnc {

class ContinuousTimeSystem : public SystemModel {
public:
    ContinuousTimeSystem();
    void init_model(const ModelFunction &state_model, const ModelFunction &output_model);
    void init_model(const StateSpace &state_space);

    // continuous time siso lti, num[b_m, b_(m-1), ..., b_0]: b_m s^m + b_(m-1) s^(m-1) + ... + b_0,
    //    den[a_n, a_(n-1), ... , a_0]: a_n s^n + a_(n-1) s^(n-1) + ... + a_0
    void init_model(const TransferFunction &transfer_function);

protected:
    const VecType &update_states(const VecType &input, double step) override;

private:
    static VecType tf_state_function(
        const VecType &states,
        const VecType &input,
        const VecType &numerator,
        const VecType &denominator);
    static VecType tf_output_function(const VecType &states, const VecType &input, double direct_gain);
};

template <typename T>
Eigen::Matrix<T, -1, 1> stdvec_2_eigvec(const std::vector<T> &std_vec) {
    Eigen::Matrix<T, -1, 1> eig_vec(std_vec.size());
    for (size_t i = 0; i != std_vec.size(); ++i) {
        eig_vec(i) = std_vec[i];
    }
    return eig_vec;
}

template <typename T>
std::vector<T> eigvec_2_stdvec(const Eigen::Matrix<T, -1, 1> &eig_vec) {
    std::vector<T> std_vec(eig_vec.size());
    for (size_t i = 0; i != (unsigned int)eig_vec.size(); ++i) {
        std_vec[i] = eig_vec(i);
    }
    return std_vec;
}

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_CYBERNETICS_CONTINUOUS_SYSTEM_MODEL_H_
