/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_UTILS_SIGNAL_UTILS_H_
#define SAFETY_GUARDIAN_COMMON_UTILS_SIGNAL_UTILS_H_

namespace deepway {
namespace safety_guardian {

// 低通滤波 / 指数移动平均 (EMA)
// 用途：平滑噪声数据（如微分计算出的加速度）。
// 参数：
//   new_value: 当前测量/计算值
//   old_value: 上一时刻的值（若无历史，可传入 0 或 new_value）
//   alpha:     平滑系数 [0.0, 1.0]。alpha 越大响应越快，越小越平滑。
//              推荐值：0.3 ~ 0.5
// 返回：滤波后的值
inline double LowPassFilter(double new_value, double old_value, double alpha) {
  return alpha * new_value + (1.0 - alpha) * old_value;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_UTILS_SIGNAL_UTILS_H_
