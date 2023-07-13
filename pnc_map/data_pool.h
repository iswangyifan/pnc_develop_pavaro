#ifndef DATA_POOL_REFERENCE_LINE_REFERENCE_LINE_H_
#define DATA_POOL_REFERENCE_LINE_REFERENCE_LINE_H_

#include <list>

// #include "common/design_pattern/singleton.h"
#include <memory>

#include "pnc_map/reference_line.h"

class DataPool {
 public:
  DataPool() = default;
  ~DataPool() = default;
  static std::shared_ptr<DataPool> Instance() {
    static auto instance = std::make_shared<DataPool>();
    return instance;
  }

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

  //  private:
  //   DECLARE_SINGLETON(DataPool)
};

#endif  // DATA_POOL_REFERENCE_LINE_REFERENCE_LINE_H_