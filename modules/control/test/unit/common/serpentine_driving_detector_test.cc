/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include <cmath>
#include <limits>

#include "common/serpentine_driving_detector.h"

namespace deepway {
namespace control {
namespace test {

TEST(SerpentineDrivingDetectorTest, CurvedRoadAndInvalidDataResetDetection) {
  SerpentineDrivingDetector detector;

  EXPECT_FALSE(detector.IsSerpentineDrivingDetected(
      0.02, 0.1, 0.01, 10.0, 8.0));
  EXPECT_FALSE(detector.IsSerpentineDrivingDetected(
      0.0, std::nan(""), 0.0, 0.0, 0.0));
  EXPECT_FALSE(detector.IsSerpentineDrivingDetected(
      0.0, 0.0, std::numeric_limits<double>::infinity(), 0.0, 0.0));
}

TEST(SerpentineDrivingDetectorTest, OscillatingStraightRoadTriggersAndReset) {
  SerpentineDrivingDetector detector;
  SerpentineDrivingParam param;
  param.window_frame_cnt = 300;
  param.min_sample = 20;
  param.lat_err_cross_zero_thresh = 2;
  param.heading_err_cross_zero_thresh = 2;
  param.steer_req_reverse_thresh = 2;
  param.steer_act_reverse_thresh = 2;
  param.steer_slope_reverse_thresh = 2;
  param.lat_err_peak_thresh = 0.02;
  param.heading_err_peak_thresh = 0.003;
  param.steer_req_peak_thresh = 4.0;
  param.steer_act_peak_thresh = 3.0;
  param.steer_slope_peak_thresh = 0.1;
  param.hold_frame_thresh = 5;
  detector.Update(param);

  bool detected = false;
  for (int i = 0; i < 80; ++i) {
    double sign = (i % 4 < 2) ? 1.0 : -1.0;
    detected = detector.IsSerpentineDrivingDetected(
        0.0, sign * 0.05, sign * 0.006, sign * 8.0, sign * 6.0);
  }
  EXPECT_TRUE(detected);

  detector.Reset();
  EXPECT_FALSE(detector.IsSerpentineDrivingDetected(
      0.0, 0.001, 0.0001, 0.1, 0.1));
}

TEST(SerpentineDrivingDetectorTest, HoldCounterExpiresAfterNoTrigger) {
  SerpentineDrivingDetector detector;
  SerpentineDrivingParam param;
  param.window_frame_cnt = 40;
  param.min_sample = 8;
  param.hold_frame_thresh = 1;
  param.lat_err_cross_zero_thresh = 1;
  param.heading_err_cross_zero_thresh = 1;
  param.steer_req_reverse_thresh = 1;
  param.steer_act_reverse_thresh = 1;
  param.steer_slope_reverse_thresh = 1;
  detector.Update(param);

  bool detected = false;
  for (int i = 0; i < 40; ++i) {
    double sign = (i % 2 == 0) ? 1.0 : -1.0;
    detected = detector.IsSerpentineDrivingDetected(
        0.0, sign * 0.1, sign * 0.01, sign * 10.0, sign * 8.0);
  }
  EXPECT_TRUE(detected);
  detector.Reset();
  EXPECT_FALSE(detector.IsSerpentineDrivingDetected(
      0.0, 0.0, 0.0, 0.0, 0.0));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
