/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_
#define COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_

namespace deepway {
namespace pnc {
  
class SteeringAdaptiveFilter {
public:
    /**
     * @brief 构造普通一阶低通滤波器
     * @param tau 时间常数（单位：s）
     * @param dt  控制周期，例如 0.02s
     */
    SteeringAdaptiveFilter(
        double tau = 0.20,
        double dt = 0.02
    );

    void Init(
        const double tau = 0.20,
        const double dt = 0.02);

    void SetTau(const double tau);

    /**
     * @brief 输入 MPC 输出的方向盘角 u_opt，返回滤波后的角度
     * @param u_opt MPC 优化输出方向盘角（单位：rad）
     */
    double Filter(double u_opt);

    /**
     * @brief 获取当前滤波后的方向盘角
     */
    double getFiltered() const;

private:
    double tau_;
    double dt_;

    double delta_filtered_; 
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_
