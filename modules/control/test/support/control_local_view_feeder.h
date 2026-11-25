/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TEST_SUPPORT_CONTROL_LOCAL_VIEW_FEEDER_H_
#define CONTROL_TEST_SUPPORT_CONTROL_LOCAL_VIEW_FEEDER_H_

#include <memory>
#include <string>

#include "common/local_view.h"

namespace deepway {
namespace control {
namespace test {

class ControlLocalViewFeeder {
 public:
  ControlLocalViewFeeder();
  bool Feed(const std::string& topic, const std::string& payload);
  LocalView& local_view() { return local_view_; }
  const LocalView& local_view() const { return local_view_; }

 private:
  template <typename Msg>
  static std::shared_ptr<Msg> Parse(const std::string& payload) {
    auto msg = std::make_shared<Msg>();
    return msg->ParseFromString(payload) ? msg : nullptr;
  }

  LocalView local_view_;
};

}  // namespace test
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TEST_SUPPORT_CONTROL_LOCAL_VIEW_FEEDER_H_
