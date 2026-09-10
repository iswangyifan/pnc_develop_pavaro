#include "common/serpentine_driving_detector.h"
#include <algorithm>
#include <cmath>

namespace deepway {
namespace control {

void SerpentineDrivingDetector::Reset() {
  lat_err_buf_.clear();
  heading_err_buf_.clear();
  steer_req_buf_.clear();
  steer_act_buf_.clear();
  steer_trend_analyzer_.Clear();
  trigger_hold_cnt_ = 0;
}

void SerpentineDrivingDetector::Update(const SerpentineDrivingParam& param) {
  kappa_thresh_ = param.kappa_thresh;
  window_frame_cnt_ = param.window_frame_cnt;
  min_sample_ = param.min_sample;

  lat_err_cross_zero_thresh_ = param.lat_err_cross_zero_thresh;
  heading_err_cross_zero_thresh_ = param.heading_err_cross_zero_thresh;
  steer_req_reverse_thresh_ = param.steer_req_reverse_thresh;
  steer_act_reverse_thresh_ = param.steer_act_reverse_thresh;
  steer_slope_reverse_thresh_ = param.steer_slope_reverse_thresh;

  lat_err_peak_thresh_ = param.lat_err_peak_thresh;
  heading_err_peak_thresh_ = param.heading_err_peak_thresh;
  steer_req_peak_thresh_ = param.steer_req_peak_thresh;
  steer_act_peak_thresh_ = param.steer_act_peak_thresh;
  steer_slope_peak_thresh_ = param.steer_slope_peak_thresh;

  lat_err_zero_thresh_ = param.lat_err_peak_thresh / 5.0;
  heading_err_zero_thresh_ = param.heading_err_peak_thresh / 5.0;
  steer_req_zero_thresh_ = param.steer_req_peak_thresh / 10.0;
  steer_act_zero_thresh_ = param.steer_act_peak_thresh / 10.0;
  steer_slope_zero_thresh_ = param.steer_slope_peak_thresh / 8.0;

  hold_frame_thresh_ = param.hold_frame_thresh;
}

bool SerpentineDrivingDetector::IsSerpentineDrivingDetected(
    double kappa,
    double lateral_error,
    double heading_error,
    double steering_request,
    double steering_actual) {

  // 弯道直接重置，不检测画龙
  if (std::fabs(kappa) > kappa_thresh_) {
    Reset();
    return false;
  }

  // ===== 输入脏数据保护：NaN / Inf 直接丢弃 =====
  auto is_invalid = [](double v) {
    return std::isnan(v) || std::isinf(v);
  };
  if (is_invalid(lateral_error) || is_invalid(heading_error)
      || is_invalid(steering_request) || is_invalid(steering_actual)) {
    Reset();
    return false;
  }

  // zjc@20260909 Add steer-slope to the serpentine‑driving judgment conditions
  const int kMaxFrameCount = 30;  // 取比较大的范围，避免轻微毛刺抖动判断来回过0
  steer_trend_analyzer_.SetMaxFrame(kMaxFrameCount);
  steer_trend_analyzer_.Push(steering_request);
  double steer_slope = steer_trend_analyzer_.GetTrendSlope();
  ADEBUG << "steer_slope: " << steer_slope;

  // 填充滑动窗口
  lat_err_buf_.push_back(lateral_error);
  heading_err_buf_.push_back(heading_error);
  steer_req_buf_.push_back(steering_request);
  steer_act_buf_.push_back(steering_actual);
  steer_slope_buf_.push_back(steer_slope);

  while (lat_err_buf_.size() > window_frame_cnt_) lat_err_buf_.pop_front();
  while (heading_err_buf_.size() > window_frame_cnt_) heading_err_buf_.pop_front();
  while (steer_req_buf_.size() > window_frame_cnt_) steer_req_buf_.pop_front();
  while (steer_act_buf_.size() > window_frame_cnt_) steer_act_buf_.pop_front();
  while (steer_slope_buf_.size() > window_frame_cnt_) steer_slope_buf_.pop_front();

  // 样本不足，不触发
  if (lat_err_buf_.size() < min_sample_) {
    trigger_hold_cnt_ = 0;
    return false;
  }

  // 符号函数，带独立死区
  auto sign_func = [](double val, double eps) -> int8_t {
    if (val > eps) return 1;
    if (val < -eps) return -1;
    return 0;
  };

  int32_t lat_cross = 0;
  int32_t head_cross = 0;
  int32_t req_rev = 0;
  int32_t act_rev = 0;
  int32_t slope_rev = 0;

  double lat_err_abs_sum = 0.0;
  double head_err_abs_sum = 0.0;
  double req_abs_sum = 0.0;
  double act_abs_sum = 0.0;
  double slope_abs_sum = 0.0;

  // 状态机：记录上一次有效非零符号，解决跨死区丢失换向
  int8_t last_valid_lat = 0;
  int8_t last_valid_head = 0;
  int8_t last_valid_req = 0;
  int8_t last_valid_act = 0;
  int8_t last_valid_slope = 0;

  const size_t N = lat_err_buf_.size();
  for (size_t i = 0; i < N; ++i) {
    // 横向误差
    double val_lat = lat_err_buf_[i];
    int8_t s_lat = sign_func(val_lat, lat_err_zero_thresh_);
    if (s_lat != 0) {
      if (last_valid_lat != 0 && s_lat != last_valid_lat) {
        lat_cross++;
      }
      last_valid_lat = s_lat;
    }
    lat_err_abs_sum += std::fabs(val_lat);

    // 航向误差
    double val_head = heading_err_buf_[i];
    int8_t s_head = sign_func(val_head, heading_err_zero_thresh_);
    if (s_head != 0) {
      if (last_valid_head != 0 && s_head != last_valid_head) {
        head_cross++;
      }
      last_valid_head = s_head;
    }
    head_err_abs_sum += std::fabs(val_head);

    // 请求方向盘转角
    double val_req = steer_req_buf_[i];
    int8_t s_req = sign_func(val_req, steer_req_zero_thresh_);
    if (s_req != 0) {
      if (last_valid_req != 0 && s_req != last_valid_req) {
        req_rev++;
      }
      last_valid_req = s_req;
    }
    req_abs_sum += std::fabs(val_req);

    // 实际方向盘转角
    double val_act = steer_act_buf_[i];
    int8_t s_act = sign_func(val_act, steer_act_zero_thresh_);
    if (s_act != 0) {
      if (last_valid_act != 0 && s_act != last_valid_act) {
        act_rev++;
      }
      last_valid_act = s_act;
    }
    act_abs_sum += std::fabs(val_act);

    // 方向盘转角斜率
    double val_slope = steer_slope_buf_[i];
    int8_t s_slope = sign_func(val_slope, steer_slope_zero_thresh_);
    if (s_slope != 0) {
      if (last_valid_slope != 0 && s_slope != last_valid_slope) {
        slope_rev++;
      }
      last_valid_slope = s_slope;
    }
    slope_abs_sum += std::fabs(val_slope);
  }

  double lat_abs_mean = lat_err_abs_sum / N;
  double head_abs_mean = head_err_abs_sum / N;
  double req_abs_mean = req_abs_sum / N;
  double act_abs_mean = act_abs_sum / N;
  double slope_abs_mean = slope_abs_sum / N;

  ADEBUG << "lat_cross: " << lat_cross;
  ADEBUG << "head_cross: " << head_cross;
  ADEBUG << "req_rev: " << req_rev;
  ADEBUG << "act_rev: " << act_rev;
  ADEBUG << "slope_rev: " << slope_rev;
  ADEBUG << "lat_abs_mean: " << lat_abs_mean;
  ADEBUG << "head_abs_mean: " << head_abs_mean;
  ADEBUG << "req_abs_mean: " << req_abs_mean;
  ADEBUG << "act_abs_mean: " << act_abs_mean;
  ADEBUG << "slope_abs_mean: " << slope_abs_mean;

  // 正弦MAV≈0.637*A，取近似0.6
  bool lat_amp_ok = lat_abs_mean >= 0.6 * lat_err_peak_thresh_;
  bool head_amp_ok = head_abs_mean >= 0.6 * heading_err_peak_thresh_;
  bool req_amp_ok = req_abs_mean >= 0.6 * steer_req_peak_thresh_;
  bool act_amp_ok = act_abs_mean >= 0.6 * steer_act_peak_thresh_;
  bool slope_amp_ok = slope_abs_mean >= 0.6 * steer_slope_peak_thresh_;

  bool lat_err_serp = lat_cross >= lat_err_cross_zero_thresh_ && lat_amp_ok;
  bool head_err_serp = head_cross >= heading_err_cross_zero_thresh_ && head_amp_ok;
  bool req_rev_serp = req_rev >= steer_req_reverse_thresh_ && req_amp_ok;
  bool act_rev_serp = act_rev >= steer_act_reverse_thresh_ && act_amp_ok;
  // 设定翻转次数上限，避免毛刺判断翻转次数过多
  bool slope_rev_serp = slope_rev <= 8 && slope_rev >= steer_slope_reverse_thresh_ && slope_amp_ok;
  ADEBUG << "lat_err_serp: " << lat_err_serp;
  ADEBUG << "head_err_serp: " << head_err_serp;
  ADEBUG << "req_rev_serp: " << req_rev_serp;
  ADEBUG << "act_rev_serp: " << act_rev_serp;
  ADEBUG << "slope_rev_serp: " << slope_rev_serp;

  bool raw_trigger = lat_err_serp && (head_err_serp || req_rev_serp || act_rev_serp || slope_rev_serp);
  bool result = false;

  if (raw_trigger) {
    trigger_hold_cnt_ = hold_frame_thresh_;
    result = true;
  } else {
    if (trigger_hold_cnt_ > 0) {
      trigger_hold_cnt_--;
      result = true;
    } else {
      result = false;
    }
  }

  ADEBUG << "raw_trigger: " << raw_trigger;
  ADEBUG << "trigger_hold_cnt: " << trigger_hold_cnt_;

  return result;
}

} // namespace control
} // namespace deepway
