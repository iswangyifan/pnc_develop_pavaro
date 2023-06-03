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
  static double NowInSecondes();
  static double NowInMilliSeconds();
  static double NowInNanoSeconds();
  static std::string NowInDate();
  static std::string NowInDateWithSec(const double sec);

 private:
  static uint64_t Now();
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_TIMER_TIMER_H_
