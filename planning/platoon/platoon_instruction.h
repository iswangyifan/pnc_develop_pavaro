/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_PLATOON_INSTRUCTION_H_
#define PLANNING_PLATOON_PLATOON_INSTRUCTION_H_

#include "common/design_pattern/singleton.h"
#include "common/logger/logger.h"
#include "platoon.pb.h"

namespace deepway {
namespace planning {

class PlatoonInstruction {
 public:
  void Update() {}

  PlatoonCommand commond() {
    return commond_;
  }
  
 private:
  PlatoonCommand commond_;
 private:
  PlatoonInstruction() {}
  DECLARE_SINGLETON(PlatoonInstruction)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_PLATOON_INSTRUCTION_H_