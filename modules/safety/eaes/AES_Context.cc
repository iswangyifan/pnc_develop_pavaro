/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// AES_Context.cc
#include "AES_Context.h"

namespace deepway {
namespace safety {

// =================<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>=======================
void ObjectContext::UpdateMainTarget() {
  if (main_target_idx < MAX_OBJ_NUM && tracked[main_target_idx].ID != 0) {
    main_target = tracked[main_target_idx];
  } else {
    main_target_idx = 0;
    memset(&main_target, 0, sizeof(main_target));
  }
}
// =================<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>=======================

void AESStateMemory::InitKalman() {
  yaw_kf.Init(0.0f, 1.0f, 0.005f, 0.03f);
  lon_acc_kf.Init(0.0f, 1.0f, 0.05f, 0.3f);
  lat_acc_kf.Init(0.0f, 1.0f, 0.1f, 0.6f);
}

void AESOutput::Reset() {
  emergency_steering_required = false;
  steering_angle_deg = 0.0f;
  steering_rate_dps = 0.0f;
  steering_valid = false;
  aeb_intervention = false;
  aes_intervention = false;
  emergency_brake_required = false;
  brake_deceleration_mps2 = 0.0f;
  decelerate_isvalid = false;
}

}  // namespace safety
}  // namespace deepway