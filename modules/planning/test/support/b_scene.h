#ifndef PLANNING_TEST_SUPPORT_B_SCENE_H_
#define PLANNING_TEST_SUPPORT_B_SCENE_H_

#include <memory>
#include <string>
#include <vector>

#include "common/frame/frame.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Warm replay + editable LocalView + FrameSnapshot for single-task tests.
// Vehicle frame: ego at origin, x forward, y left. Replay lane ids: "45" ego
// lane (leftmost), "44" right neighbour, "9999" leader virtual line.
class BScene {
 public:
  struct Obs {
    int id = 1;
    double x = 20.0;  // box center
    double y = 0.0;
    double heading = 0.0;
    double length = 4.5;
    double width = 2.0;
    double speed = 0.0;  // along heading
    bool is_static = true;
    pnc::PerceptionObstacle::Type type = pnc::PerceptionObstacle::VEHICLE;
    pnc::PerceptionObstacle::SubType sub_type = pnc::PerceptionObstacle::ST_CAR;
  };

  bool Init(int warm_frames = 20);
  LocalView* local_view() { return runner_.feeder()->mutable_local_view(); }

  // Drops all replay obstacles (guard rails included).
  void ClearObstacles();
  void AddObstacle(const Obs& obs);
  // Polygon-only (OCC) obstacle from vehicle-frame corners.
  void AddOcc(const std::vector<std::pair<double, double>>& corners,
              double speed = 0.0);
  // Straight OCC strip [x0, x1] x [y0, y1].
  void AddOccBox(double x0, double x1, double y0, double y1);

  // Rebuilds Frame from the (edited) LocalView.
  bool Build();

  Frame* frame() { return snapshot_.frame(); }
  PlanningInternal* internal() { return snapshot_.internal().get(); }
  const std::shared_ptr<PlanningInternal>& internal_ptr() {
    return snapshot_.internal();
  }
  PlanningStatus* status() { return internal()->mutable_planning_status(); }
  std::shared_ptr<ReferenceLineInfo> Line(const std::string& id);
  static ReferenceLine* MutableLine(const std::shared_ptr<ReferenceLineInfo>& info) {
    return const_cast<ReferenceLine*>(&info->reference_line());
  }
  void SetScenario(pnc::ScenarioType scenario, pnc::StageType stage);

  PlanningReplayRunner& runner() { return runner_; }

 private:
  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_B_SCENE_H_
