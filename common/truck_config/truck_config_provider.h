/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_TRUCK_CONFIG_PROVIDER_H_
#define COMMON_TRUCK_CONFIG_PROVIDER_H_

#include <string>
#include "common/design_pattern/singleton.h"
#include "truck_config.pb.h"

namespace deepway {
namespace pnc {

class TruckConfigProvider {
 public:
  static const TruckConfig& GetConfig();

 private:
  static void Init();
 private:
  static bool is_init_;
  static TruckConfig truck_config_;
  DISALLOW_COPY_AND_ASSIGN(TruckConfigProvider)
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_TRUCK_CONFIG_PROVIDER_H_