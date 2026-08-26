/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_MODEL_MODEL_ISSUE_H_
#define SAFETY_GUARDIAN_COMMON_MODEL_MODEL_ISSUE_H_

#include <string>

namespace deepway {
namespace safety_guardian {

struct ModelIssue {
  std::string code;
  std::string reason;
  std::string target_id;
  std::string metric_name;
  double metric_value = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_MODEL_MODEL_ISSUE_H_
