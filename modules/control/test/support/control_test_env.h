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

#include "task_config.pb.h"

namespace deepway {
namespace control {
namespace test {

// Process-wide test setup: config paths, gflags, sim clock.
class ControlTestEnv {
 public:
  // modules/configs in the source tree.
  static std::string ConfigDir();
  static std::string ConfigPath(const std::string& relative);
  // modules/control/tasks (test data directory).
  static std::string DataPath(const std::string& relative);

  // Default task config from the control scenario config for the task type.
  static bool DefaultTaskConfig(pnc::TaskType type, pnc::TaskConfig* config);

  // Load control gflags and config file paths the way ControlNode does.
  static bool InitFlags();

  // Sim clock drives pnc::Time::Now*.
  static void SetSimTime(double seconds);
  static void SetSimTimeNs(uint64_t ns);
  static double SimTime();
};

}  // namespace test
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TEST_SUPPORT_CONTROL_TEST_ENV_H_
