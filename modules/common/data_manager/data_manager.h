/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_DATA_MANAGER_DATA_MANAGER_H_
#define COMMON_DATA_MANAGER_DATA_MANAGER_H_

#include "common/design_pattern/singleton.h"
#include "common/data_manager/data_ring_repo.h"
#include "localization.pb.h"

namespace deepway {
namespace pnc {

struct LocalizePose {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  bool is_valid = false;
};

class DataManager {
 public:
  //DataRingRepo<LocalizePose> localize_state_repo_ = DataRingRepo<LocalizePose>(50);
  DataRingRepo<LocalizePose> localize_state_repo_{50};

 private:
  DataManager() {}
  DECLARE_SINGLETON(DataManager)
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_DATA_MANAGER_DATA_MANAGER_H_