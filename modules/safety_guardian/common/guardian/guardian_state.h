/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_GUARDIAN_STATE_H_
#define SAFETY_GUARDIAN_INTERFACES_GUARDIAN_STATE_H_

namespace deepway {
namespace safety_guardian {

enum class GuardianState {
  OBSERVE = 0,
  WARN = 1,
  REQUEST_MAIN_FUNCTION = 2,
  CONSTRAIN = 3,
  OVERRIDE = 4,
  RECOVER = 5,
  FAILSAFE = 6,
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_GUARDIAN_STATE_H_
