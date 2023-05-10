/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef TEST_DATA_DEMO_H_
#define TEST_DATA_DEMO_H_

#include <string>

#include "planning/common/frame/frame.h"
#include "planning/common/reference_line_info/reference_line_info.h"

namespace deepway {
namespace test {

class DemoTask {
 public:
  DemoTask() = default;
  ~DemoTask() = default;
  void Init();
  void Reset();

  bool Process(planning::ReferenceLineInfo* const reference_line_info, 
               planning::Frame* const frame);

  const std::string& name() {
    return name_;
  }

 protected:
  std::string name_;
};

} // namespace test
} // namespace deepway

#endif // TEST_DATA_DEMO_H_