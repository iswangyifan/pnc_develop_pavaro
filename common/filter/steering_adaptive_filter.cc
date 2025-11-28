/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/filter/steering_adaptive_filter.h"
namespace deepway {
namespace pnc {

SteeringAdaptiveFilter::SteeringAdaptiveFilter(
    double tau_base,
    double tau_min,
    double k_v,
    double k_delta,
    double dt
) : tau_base_(tau_base),
    tau_min_(tau_min),
    k_v_(k_v),
    k_delta_(k_delta),
    dt_(dt),
    delta_filtered_(0.0)
{}

void SteeringAdaptiveFilter::Init(
        const double tau_base,
        const double tau_min,
        const double k_v,
        const double k_delta,
        const double dt) {
    tau_base_= tau_base;
    tau_min_= tau_min;
    k_v_= k_v;
    k_delta_= k_delta;
    dt_= dt;
}

double SteeringAdaptiveFilter::Filter(double u_opt, double v)
{
    double abs_delta = std::fabs(u_opt);

    // -------------------------------
    // 计算自适应时间常数 tau_eff
    // -------------------------------
    // 速度越快 → 滤得少（响应快）
    // 转角越大 → 滤得多（过大弯时方向盘抖动小点）
    const double tau_max = 1.0;
    double tau_eff = tau_base_ / (1.0 + k_v_ * v) + k_delta_ * abs_delta;
    if (tau_eff < tau_min_) tau_eff = tau_min_;
    if (tau_eff > tau_max) tau_eff = tau_max;

    // -------------------------------
    // 一阶指数低通滤波
    // -------------------------------
    double alpha = dt_ / (tau_eff + dt_);
    delta_filtered_ += alpha * (u_opt - delta_filtered_);

    return delta_filtered_;
}


double SteeringAdaptiveFilter::getFiltered() const
{
    return delta_filtered_;
}

}  // namespace pnc
}  // namespace deepway