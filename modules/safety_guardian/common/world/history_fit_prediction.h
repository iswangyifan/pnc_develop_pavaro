/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_GUARDIAN_COMMON_WORLD_HISTORY_FIT_PREDICTION_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_HISTORY_FIT_PREDICTION_H_

#include <limits>
#include <string>
#include <vector>

namespace deepway {
namespace safety_guardian {

// All XY geometry is in the current vehicle frame. Shared algorithm result.
struct HistoryFitPoint {
  double x = 0.0;
  double y = 0.0;
  double t = 0.0;
  double s = 0.0;
  double l = 0.0;
};

struct HistoryFitPrediction {
  bool valid = false;
  bool in_roi = false;
  bool truncated = false;
  std::string mode = "XY";
  std::string reason = "disabled";
  std::string reference_id;
  std::string reference_type;
  double reference_timestamp_sec = 0.0;
  // Historical fit rates for direction/diagnostics only. Prediction time is
  // parameterized by native speed along the fitted XY geometry.
  double s_dot = 0.0;
  double l_dot = 0.0;
  double s_residual_m = 0.0;
  double l_residual_m = 0.0;
  double span_sec = 0.0;
  double roi_rear_s = 0.0;
  double roi_front_s = 0.0;
  double roi_half_width_m = 0.0;
  // |heading - reference tangent| at the center projection, folded to
  // [0, 90] deg. NaN until the center projects onto the reference.
  double heading_diff_deg = std::numeric_limits<double>::quiet_NaN();
  std::vector<HistoryFitPoint> history;
  std::vector<HistoryFitPoint> reference;
  std::vector<HistoryFitPoint> prediction;
};

}  // namespace safety_guardian
}  // namespace deepway
#endif
