#ifndef PLANNING_TEST_SUPPORT_C_CHAIN_FIXTURE_H_
#define PLANNING_TEST_SUPPORT_C_CHAIN_FIXTURE_H_

#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "tasks/task.h"

namespace deepway {
namespace planning {
namespace test {

// Replays a few frames to warm up singletons, then runs the path/speed task
// chain (as in a lane-follow / emergency stage) on one frame snapshot.
class CChainFixture : public ::testing::Test {
 protected:
  // Replay record (relative to test/data) and warm-up frame count.
  virtual std::string Record() const { return "replay/l4_37376_lc_cancel.rec.gz"; }
  virtual int WarmupFrames() const { return 20; }

  void SetUp() override;

  // Rebuilds the frame from the (possibly edited) local view.
  bool Rebuild();

  // Drops all predicted obstacles, then rebuilds.
  bool RebuildWithoutObstacles();

  // Forces localization/chassis speed (flushes the median filter), rebuilds.
  bool RebuildWithEgoSpeed(double speed);

  // Sets the pattern (PLATOON / AUTONOMY) the speed tasks branch on.
  void SetPattern(PatternType pattern);

  // Ego's current lane (falls back to the first non-leader line).
  std::shared_ptr<ReferenceLineInfo> LaneInfo();

  // Ego front s on the reference line of info.
  static double EgoS(const std::shared_ptr<ReferenceLineInfo>& info);

  // Adds an obstacle at (s, l) of info's reference line, moving at `speed`
  // along it and `lateral_speed` to the left (with a predicted trajectory
  // unless is_static).
  static Obstacle* AddLaneObstacle(
      const std::shared_ptr<ReferenceLineInfo>& info, const std::string& id,
      int perception_id, double s, double l, double speed, bool is_static,
      double length = 8.0, double width = 2.5, double lateral_speed = 0.0);

  // Task from TaskFactory with the default config of the type.
  static std::shared_ptr<Task> MakeTask(pnc::TaskType type);

  // Runs the task types in order on info; stops at the first failure.
  bool RunChain(const std::shared_ptr<ReferenceLineInfo>& info,
                const std::vector<pnc::TaskType>& types);

  static std::vector<pnc::TaskType> PathTasks();
  static std::vector<pnc::TaskType> SpeedTasks();
  static std::vector<pnc::TaskType> FullChain();

  PlanningReplayRunner runner_;
  LocalView local_view_;
  std::unique_ptr<FrameSnapshot> snapshot_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_C_CHAIN_FIXTURE_H_
