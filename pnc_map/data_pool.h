/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_DATA_POOL_H_
#define PNC_MAP_DATA_POOL_H_

#include <list>

#include "common/design_pattern/singleton.h"
#include "pnc_map/reference_line.h"

namespace deepway {
namespace pnc_map {
class DataPool {
 public:
  void set_reference_lines(
      const std::list<deepway::pnc_map::ReferenceLine>& ref_lines) {
    reference_lines_ = ref_lines;
  }

  std::list<deepway::pnc_map::ReferenceLine>& reference_lines() {
    return reference_lines_;
  }

  void clear() { reference_lines_.clear(); }

 private:
  std::list<deepway::pnc_map::ReferenceLine> reference_lines_;

 private:
  DataPool() {}
  DECLARE_SINGLETON(DataPool)
};

} // namespace pnc_map
} // namespace deepway

#endif // PNC_MAP_DATA_POOL_H_