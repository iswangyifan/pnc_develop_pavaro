/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_COMMON_CASCADE_PID_H_
#define SAFETY_COMMON_CASCADE_PID_H_

#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

class SimplePID {
 public:
  SimplePID() = default;
  SimplePID(double kp, double ki, double kd, double dt,
            double integral_max = 0.0)
      : kp_(kp),
        ki_(ki),
        kd_(kd),
        dt_(dt),
        integral_max_(integral_max),
        integral_(0.0),
        prev_error_(0.0) {}

  void Reset() {
    integral_ = 0.0;
    prev_error_ = 0.0;
  }

  void SetGains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
  }

  double Update(double error) {
    double P = kp_ * error;
    integral_ += ki_ * error * dt_;
    integral_ = pnc::Clamp(integral_, -integral_max_, integral_max_);
    double I = integral_;

    double derivative = (error - prev_error_) / dt_;
    double D = kd_ * derivative;
    prev_error_ = error;
    return P + I + D;
  }

 private:
  double kp_, ki_, kd_, dt_, integral_max_;
  double integral_, prev_error_;
};

class CascadePid {
 public:
  CascadePid() = default;
  /**
   * @param wheelbase   轴距（米）
   * @param dt          控制周期（秒）
   * @param kp_y        外环比例增益
   * @param kp_psi      内环比例增益
   * @param kd_psi      内环微分增益
   * @param max_yaw_des     最大期望航向角（弧度）
   * @param max_yaw_rate    最大期望横摆角速度（弧度/秒）
   * @param max_delta       最大前轮转角（弧度）
   * @param max_delta_rate  最大前轮转角变化率（弧度/秒）
   * @param max_delta_ff    前馈前轮转角独立限幅（弧度），默认 0.05
   *                        用于抑制大曲率时前馈过猛导致初始转向过快
   */
  CascadePid(double wheelbase, double dt, double kp_y = 0.5,
             double kp_psi = 1.0, double kd_psi = 0.5, double max_yaw_des = 0.2,
             double max_yaw_rate = 0.6, double max_delta = 0.4,
             double max_delta_rate = 0.5, double max_delta_ff = 0.05);

  void Reset();

  void SetGains(double kp_y, double kp_psi, double kd_psi);

  /**
   * @brief 主计算函数
   * @param y_ref     期望横向位置（米，左正右负）
   * @param ay_ref    期望横向加速度（米/秒²，来自轨迹规划的前馈）
   * @param y_act     实际横向位置（米）
   * @param psi_act   实际航向角（弧度，可由 IMU 或速度方向计算）
   * @param v_mps     车速（米/秒）
   * @return 期望前轮转角（弧度）
   */
  double Compute(double y_ref, double ay_ref, double y_act, double psi_act,
                 double v_mps);

 private:
  double wheelbase_{5.9};
  double dt_;

  double kp_y_;
  double max_yaw_des_;

  SimplePID inner_pid_;  // 复用 SimplePID，设置 ki=0 以实现 PD

  double max_yaw_rate_;
  double max_delta_;
  double max_delta_rate_;
  double max_delta_ff_;

  double prev_delta_cmd_;
  double prev_time_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_CASCADE_PID_H_