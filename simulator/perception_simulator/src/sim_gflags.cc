/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "sim_gflags.h"

DEFINE_double(kp, 0.1 ,"kp.");

DEFINE_double(ki, 0.1, "ki.");

DEFINE_double(kd, 0.0, "ki.");

DEFINE_double(integrator_saturation_high, 1.0, "integrator_saturation_high.");

DEFINE_double(integrator_saturation_low, -1.0, "integrator_saturation_low.");
