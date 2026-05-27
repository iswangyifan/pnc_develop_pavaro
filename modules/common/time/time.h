/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_TIMER_TIMER_H_
#define COMMON_TIMER_TIMER_H_

#include <chrono>
#include <string>

namespace deepway {
namespace pnc {

class Time {
 public:
  static double NowInSeconds();
  static double NowInMilliSeconds();
  static double NowInNanoSeconds();
  // Always returns wall-clock time regardless of use_sim_time.
  // Use these for performance measurement (duration within a single cycle).
  static double WallNowInSeconds();
  static double WallNowInMilliSeconds();
  static std::string NowInDate();
  static std::string NowInDateWithSec(const double sec);

 private:
  static uint64_t Now();
  static uint64_t WallNow();
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_TIMER_TIMER_H_
