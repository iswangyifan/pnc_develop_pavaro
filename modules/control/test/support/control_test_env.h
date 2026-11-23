/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TEST_SUPPORT_CONTROL_TEST_ENV_H_
#define CONTROL_TEST_SUPPORT_CONTROL_TEST_ENV_H_

#ifndef CONTROL_TEST_CONFIG_DIR
#define CONTROL_TEST_CONFIG_DIR ""
#endif

#ifndef CONTROL_TEST_DATA_DIR
#define CONTROL_TEST_DATA_DIR ""
#endif

#include <string>

namespace deepway {
namespace control {
namespace test {

inline std::string ControlConfigDir() { return CONTROL_TEST_CONFIG_DIR; }
inline std::string ControlTestDataDir() { return CONTROL_TEST_DATA_DIR; }

}  // namespace test
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TEST_SUPPORT_CONTROL_TEST_ENV_H_
