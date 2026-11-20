#ifndef PLANNING_TEST_SUPPORT_PLANNING_TEST_ENV_H_
#define PLANNING_TEST_SUPPORT_PLANNING_TEST_ENV_H_

#include <string>

#include "task_config.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Process-wide test setup: config paths, gflags, sim clock.
class PlanningTestEnv {
 public:
  // modules/configs in the source tree.
  static std::string ConfigDir();
  static std::string ConfigPath(const std::string& relative);
  // modules/planning/test/data.
  static std::string DataPath(const std::string& relative);
  // Proto config passed to Planning::Init.
  static std::string PlanningConfigPath();

  // default_task_config entry of planning.pb.txt for the task type.
  static bool DefaultTaskConfig(pnc::TaskType type, pnc::TaskConfig* config);

  // Load planning gflags and config file paths the way PlanningNode does.
  static bool InitFlags();

  // Sim clock drives pnc::Time::Now*.
  static void SetSimTime(double seconds);
  static void SetSimTimeNs(uint64_t ns);
  static double SimTime();
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_PLANNING_TEST_ENV_H_
