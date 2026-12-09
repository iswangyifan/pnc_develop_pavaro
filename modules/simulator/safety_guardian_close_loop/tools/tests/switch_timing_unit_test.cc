#include <cassert>
#include <iostream>
#include <limits>
#include "switch_timing.h"

int main() {
  using deepway::simulator::ReplayLocalizationTime;
  using deepway::simulator::HasUsableResetPose;
  localization_msgs::msg::LocalizeOutput msg;
  assert(ReplayLocalizationTime(msg) == 0.0);
  msg.mutable_common_header()->set_timestamp_sec(1786069044.005345);
  assert(ReplayLocalizationTime(msg) == 1786069044.005345);
  msg.set_utc_time_sec(1786069044.1);
  assert(ReplayLocalizationTime(msg) == 1786069044.1);
  msg.set_utc_time_sec(NAN);
  assert(ReplayLocalizationTime(msg) == 1786069044.005345);
  msg.mutable_common_header()->set_timestamp_sec(0);
  msg.set_sys_time_us(1786069044000000ULL);
  assert(ReplayLocalizationTime(msg) == 1786069044.0);
  msg.set_sys_time_us(12000000);
  assert(ReplayLocalizationTime(msg) == 0.0);
  assert(!HasUsableResetPose(msg));
  auto* pose = msg.mutable_local_localize_result();
  pose->mutable_position()->set_x(1.0);
  pose->mutable_euler_ypr()->set_x(0.0);
  assert(HasUsableResetPose(msg));
  pose->mutable_position()->set_x(std::numeric_limits<double>::infinity());
  assert(!HasUsableResetPose(msg));
  std::cout << "switch timing tests passed\n";
}
