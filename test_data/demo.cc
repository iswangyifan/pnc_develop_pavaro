/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "test_data/demo.h"

namespace deepway {
namespace test {

bool DemoTask::Process(planning::ReferenceLineInfo* const reference_line_info, 
                       planning::Frame* const frame) {
  return true;
}

} // namespace test
} // namespace deepway