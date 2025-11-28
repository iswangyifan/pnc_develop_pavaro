/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_
#define COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_
#include <cmath>

namespace deepway {
namespace pnc {
  
class SteeringAdaptiveFilter {
public:
    /**
     * @brief 构造方向盘自适应滤波器
     * @param tau_base 基础滤波时间常数（越大越平稳）
     * @param tau_lower 最小滤波时间常数
     * @param k_v      速度敏感系数（车速越高，滤波越弱）
     * @param k_delta  大转角敏感系数（转角越大，滤波越大，过大弯时方向盘抖动小点））
     * @param dt       控制周期，例如 0.02s
     */
    SteeringAdaptiveFilter(
        double tau_base = 0.25,
        double tau_tau_min = 0.20,
        double k_v = 0.10,
        double k_delta = 0.10,
        double dt = 0.02
    );

    void Init(
        const double tau_base = 0.25,
        const double tau_min = 0.20,
        const double k_v = 0.10,
        const double k_delta = 0.10,
        const double dt = 0.02);

    /**
     * @brief 输入 MPC 输出的方向盘角 u_opt，返回滤波后的角度
     * @param u_opt  MPC 优化输出方向盘角（单位：rad）
     * @param v      车辆速度（单位：m/s）
     */
    double Filter(double u_opt, double v);

    /**
     * @brief 获取当前滤波后的方向盘角
     */
    double getFiltered() const;

private:
    double tau_base_;  
    double tau_min_;  
    double k_v_;       
    double k_delta_;   
    double dt_;        

    double delta_filtered_; 
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_FILTER_STEERING_ADAPTIVE_FILTER_H_