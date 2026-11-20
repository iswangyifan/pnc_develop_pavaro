#ifndef PLANNING_TEST_SUPPORT_LS2_SCENE_H_
#define PLANNING_TEST_SUPPORT_LS2_SCENE_H_

#include <memory>
#include <string>

#include "common/frame/frame.h"
#include "common/local_view.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// One warmed replay frame plus an editable LocalView. Ego is at the origin,
// x forward and y left. Injected boxes are written in that frame; Build()
// aligns the prediction pose so CreateObstacles does not move them.
class Ls2Scene {
 public:
  struct Box {
    int id = 8101;
    double s = 0.0;
    double l = 0.0;
    double along_speed = 0.0;
    double cross_speed = 0.0;
    double heading_offset = 0.0;
    bool is_static = true;
    double length = 6.0;
    double width = 2.0;
    pnc::PerceptionObstacle::Type type = pnc::PerceptionObstacle::VEHICLE;
  };

  bool Open(const std::string& record);

  // First frame whose stage equals `stage` must fall in [nominal - 5, nominal + 5].
  // sync_runtime replays up to that frame so singletons match the entry view.
  bool Warm(int nominal, pnc::StageType stage, bool sync_runtime = true);

  int entry_frame() const { return entry_frame_; }
  const std::string& trace() const { return trace_; }

  LocalView* view();
  // align_pose writes the current truck pose into the prediction header.
  bool Build(bool align_pose = true);

  Frame* frame();
  const std::shared_ptr<PlanningInternal>& internal();
  std::shared_ptr<ReferenceLineInfo> current() const { return current_; }
  void set_current(const std::shared_ptr<ReferenceLineInfo>& info) { current_ = info; }
  double EgoS() const;

  void ClearObstacles();
  // Center on the current line. Requires a previous Build().
  bool AddBox(const Box& box);
  // Inner face `gap` meters outside the lane line. Positive gap is outside.
  bool AddBeside(int id, double s, bool left, double gap, double along_speed,
                 double heading_offset, bool is_static, double length = 6.0,
                 double width = 2.0,
                 pnc::PerceptionObstacle::Type type =
                     pnc::PerceptionObstacle::VEHICLE);
  // Polygon-only obstacle. CreateObstacles renames it to occ_<n>.
  bool AddOcc(double s, double l, double length, double width);

  void SetScenario(pnc::ScenarioType scenario, pnc::StageType stage);

 private:
  bool PutBox(const Box& box, double x, double y, double heading, double lane_theta);

  std::string record_;
  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  std::shared_ptr<ReferenceLineInfo> current_;
  int entry_frame_ = -1;
  std::string trace_;
  bool opened_ = false;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_LS2_SCENE_H_
