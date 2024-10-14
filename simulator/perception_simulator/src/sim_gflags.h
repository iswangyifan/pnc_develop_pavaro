/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIM_GFLAGS_H_
#define SIM_GFLAGS_H_

#include "gflags/gflags.h"


DECLARE_double(kp);

DECLARE_double(ki);

DECLARE_double(kd);

DECLARE_double(integrator_saturation_high);
DECLARE_double(integrator_saturation_low);

#endif  // SIM_GFLAGS_H_
