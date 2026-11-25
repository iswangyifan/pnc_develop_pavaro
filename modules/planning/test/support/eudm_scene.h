#ifndef PLANNING_TEST_SUPPORT_EUDM_SCENE_H_
#define PLANNING_TEST_SUPPORT_EUDM_SCENE_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "task_config.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Edits a LocalView copy before FrameSnapshot::Build to stage EUDM scenes.
// Poses are in the current ego vehicle frame (rear axle origin, x forward,
// y left), the frame planning works in.
class EudmScene {
 public:
  struct Agent {
    int id = 0;
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    double v = 0.0;      // along heading
    double a = 0.0;      // along heading, applied to the prediction
    double yaw_rate = 0.0;  // prediction turns with this rate
    double length = 4.5;
    double width = 1.9;
    pnc::PerceptionObstacle::Type type = pnc::PerceptionObstacle::VEHICLE;
    pnc::PerceptionObstacle::SubType sub_type = pnc::PerceptionObstacle::ST_CAR;
    double horizon = 8.0;  // prediction length, s; <= 0 for no prediction
    bool is_static = false;
  };

  static Agent Car(int id, double x, double y, double v);
  static Agent Truck(int id, double x, double y, double v);
  static Agent Cone(int id, double x, double y);
  static Agent Pedestrian(int id, double x, double y, double heading, double v);

  // Appends the agent to local_view's prediction obstacles.
  static void Add(const Agent& agent, LocalView* local_view);
  // Removes every non-leader perception obstacle (keeps polygon-only ones if keep_occ).
  static void ClearObstacles(LocalView* local_view, bool keep_occ = true);
  // Overrides ego speed in localization and chassis (TruckStateProvider uses a
  // 3-sample median, so it is primed here).
  static void SetEgoSpeed(double v, LocalView* local_view);

  // EUDM task config as the platoon scenario enables it.
  static pnc::TaskConfig EudmTaskConfig();
  static void SetScenario(pnc::ScenarioType type, const std::shared_ptr<PlanningInternal>& internal);
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_EUDM_SCENE_H_
