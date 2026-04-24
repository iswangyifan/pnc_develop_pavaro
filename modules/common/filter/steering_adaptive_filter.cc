/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>

#include "common/filter/steering_adaptive_filter.h"
namespace deepway {
namespace pnc {

SteeringAdaptiveFilter::SteeringAdaptiveFilter(
    double tau,
    double dt
) : tau_(tau),
    dt_(dt),
    delta_filtered_(0.0)
{}

void SteeringAdaptiveFilter::Init(
        const double tau,
        const double dt) {
    tau_ = tau;
    dt_= dt;
}

void SteeringAdaptiveFilter::SetTau(const double tau) {
    tau_ = tau;
}

double SteeringAdaptiveFilter::Filter(double u_opt)
{
    const double tau_eff = std::max(0.0, tau_);
    const double alpha = dt_ / (tau_eff + dt_);
    delta_filtered_ += alpha * (u_opt - delta_filtered_);

    return delta_filtered_;
}


double SteeringAdaptiveFilter::getFiltered() const
{
    return delta_filtered_;
}

}  // namespace pnc
}  // namespace deepway
