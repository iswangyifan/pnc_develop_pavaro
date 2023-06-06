/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_DESIGN_PATTERN_SINGLETON_H_
#define COMMON_DESIGN_PATTERN_SINGLETON_H_

#include <iostream>
#include <memory>
#include <mutex>

namespace deepway {
namespace pnc {


#define DISALLOW_COPY_AND_ASSIGN(classname) \
  classname(const classname &) = delete;    \
  classname &operator=(const classname &) = delete;


#define DECLARE_SINGLETON(classname)                                      \
 public:                                                                  \
  static classname *Instance() {                                          \
    static classname *instance = nullptr;                                 \
    if (!instance) {                                                      \
      static std::once_flag flag;                                         \
      std::call_once(flag,                                                \
                     [&] { instance = new (std::nothrow) classname(); }); \
    }                                                                     \
    return instance;                                                      \
  }                                                                       \
                                                                          \
 private:                                                                 \
  classname();                                                            \
  classname(const classname &) = delete;                                  \
  classname &operator=(const classname &) = delete;                       \

} // namespace pnc
} // namespace deepway

#endif // COMMON_DESIGN_PATTERN_SINGLETON_H_