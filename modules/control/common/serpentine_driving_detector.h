#ifndef CONTROL_COMMON_SERPENTINE_DRIVING_DETECTOR_H_
#define CONTROL_COMMON_SERPENTINE_DRIVING_DETECTOR_H_

#include <deque>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "common/logger.h"
#include "common/trend_analyzer.h"

namespace deepway {
namespace control {

// 画龙检测器配置参数
struct SerpentineDrivingParam {
  double kappa_thresh = 1e-3;                 // 直道曲率阈值 |kappa| < kappa_thresh
  size_t window_frame_cnt = 300U;             // 滑动窗口最大帧数，20ms周期
  size_t min_sample = 200U;                   // 最小有效采样点数
  int32_t lat_err_cross_zero_thresh = 2;      // 横差过零次数阈值
  int32_t heading_err_cross_zero_thresh = 3;  // 航向误差过零次数阈值
  int32_t steer_req_reverse_thresh = 3;       // 请求方向盘反向次数
  int32_t steer_act_reverse_thresh = 3;       // 实际方向盘反向次数
  int32_t steer_slope_reverse_thresh = 3;
  double lat_err_peak_thresh = 0.02;          // 横差振荡峰值阈值 m
  double heading_err_peak_thresh = 0.003;     // 航向误差振荡峰值阈值 rad
  double steer_req_peak_thresh = 4.0;         // 请求方向盘振荡峰值阈值 deg
  double steer_act_peak_thresh = 3.0;         // 实际方向盘振荡峰值阈值 deg
  double steer_slope_peak_thresh = 0.1;
  int hold_frame_thresh = 50;                 // 告警防抖保持帧数
};

class SerpentineDrivingDetector {
public:
  void Reset();
  /**
   * @brief 更新检测器配置参数，外部调用自定义参数
   * @param param 输入配置结构体
   */
  void Update(const SerpentineDrivingParam& param);

  /**
   * @brief 每控制周期调用，检测直道画龙（蛇行）
   * @param kappa 参考轨迹曲率
   * @param lateral_error 横向误差 m
   * @param heading_error 航向误差 rad
   * @param steering_request MPC输出方向盘角度 deg
   * @param steering_actual 底盘反馈实际方向盘 deg
   * @return true:检测到画龙；false:未检测到画龙
   */
  bool IsSerpentineDrivingDetected(
      double kappa,
      double lateral_error,
      double heading_error,
      double steering_request,
      double steering_actual);

private:
  // 内部参数成员
  double kappa_thresh_ = 1e-3;
  size_t window_frame_cnt_ = 300U;
  size_t min_sample_ = 200U;

  int32_t lat_err_cross_zero_thresh_ = 2;
  int32_t heading_err_cross_zero_thresh_ = 3;
  int32_t steer_req_reverse_thresh_ = 3;
  int32_t steer_act_reverse_thresh_ = 3;
  int32_t steer_slope_reverse_thresh_ = 3;

  double lat_err_zero_thresh_ = 0.005;
  double heading_err_zero_thresh_ = 0.0005;
  double steer_req_zero_thresh_ = 0.4;
  double steer_act_zero_thresh_ = 0.3;
  double steer_slope_zero_thresh_ = 0.01;

  double lat_err_peak_thresh_ = 0.02;
  double heading_err_peak_thresh_ = 0.003;
  double steer_req_peak_thresh_ = 4.0;
  double steer_act_peak_thresh_ = 3.0;
  double steer_slope_peak_thresh_ = 0.1;

  int hold_frame_thresh_ = 50;

  std::deque<double> lat_err_buf_;
  std::deque<double> heading_err_buf_;
  std::deque<double> steer_req_buf_;
  std::deque<double> steer_act_buf_;
  std::deque<double> steer_slope_buf_;

  int trigger_hold_cnt_{0};
  // zjc@20260909 Add steer-slope to the serpentine‑driving judgment conditions
  TrendAnalyzer steer_trend_analyzer_;
};

} // namespace control
} // namespace deepway
#endif  // CONTROL_COMMON_SERPENTINE_DRIVING_DETECTOR_H_
