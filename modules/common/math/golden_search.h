/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_GOLDEN_SEARCH_H_
#define COMMON_MATH_GOLDEN_SEARCH_H_

#include <functional>

namespace deepway {
namespace pnc {

double GoldenSearch(const std::function<double(double)> &func,
                    const double lower_bound, const double upper_bound,
                    const double tol = 1e-6);

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_GOLDEN_SEARCH_H_