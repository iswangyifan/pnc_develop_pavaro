#ifndef PLANNING_TEST_SUPPORT_PIPE_REPLAY_H_
#define PLANNING_TEST_SUPPORT_PIPE_REPLAY_H_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "common/obstacle/obstacle.h"
#include "common/path/path_boundary.h"
#include "common/speed/speed_data.h"
#include "gtest/gtest.h"
#include "scenario_config.pb.h"
#include "stage_config.pb.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "task_config.pb.h"

namespace deepway {
namespace planning {
namespace test {

// One annotated stage. warm_frames is the Run() count, so the snapshot is the
// frame at index warm_frames - 1. Stage entry is only known to ±5 frames;
// tests do not assert how long the stage stays active.
struct PipeClip {
  const char* record;
  int warm_frames;
  pnc::ScenarioType scenario;
  pnc::StageType stage;
};

// f1 creep, f2 stop. Later creep/stop (f52, f73) are the same stages.
inline const PipeClip kPipeTollCreep{
    "replay/l4_43440_toll_gate.rec.gz", 2, pnc::ScenarioType::PLATOON_TOLL_GATE,
    pnc::StageType::TOLL_GATE_CREEP_STAGE};
inline const PipeClip kPipeTollStop{
    "replay/l4_43440_toll_gate.rec.gz", 3, pnc::ScenarioType::PLATOON_TOLL_GATE,
    pnc::StageType::TOLL_GATE_STOP_STAGE};
// f22 approach, after recenter at f21.
inline const PipeClip kPipeEstopApproach{
    "replay/l4_38335_mrm_estop.rec.gz", 23, pnc::ScenarioType::EMERGENCY_STOP,
    pnc::StageType::EMERGENCY_STOP_APPROACH};
// f21 slow-down, after the pull-over lane change at f20.
inline const PipeClip kPipePullOverSlow{
    "replay/l4_39150_mrm_pullover.rec.gz", 22,
    pnc::ScenarioType::EMERGENCY_PULL_OVER,
    pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN};
// f0 follow, before the pull-over lane change at f20.
inline const PipeClip kPipeFollow{
    "replay/l4_39150_mrm_pullover.rec.gz", 1, pnc::ScenarioType::PLATOON,
    pnc::StageType::PLATOON_FOLLOW_STAGE};

// Warm a replay, then edit prediction before FrameSnapshot::Build.
// The snapshot owns a fresh PlanningInternal, so Stamp must record the stage.
class PipeReplay {
 public:
  bool Open(const PipeClip& clip);
  LocalView* view();
  bool ClearObstacles();
  // Box in the same frame as the reference line. Call before Build.
  bool AddBox(int id, double x, double y, double heading, double length,
              double width, double speed, bool is_static);
  bool AddOcc(const std::vector<std::pair<double, double>>& corners);
  bool Build(FrameSnapshot* snapshot);

  static void Stamp(PlanningInternal* internal, const PipeClip& clip);
  static std::shared_ptr<ReferenceLineInfo> Current(Frame* frame);

  const PipeClip& clip() const { return clip_; }

 private:
  PlanningReplayRunner runner_;
  PipeClip clip_{};
};

// Shared fixture. Helpers that do not touch fixture state are static.
class PipeTask : public ::testing::Test {
 protected:
  bool OpenClip(const PipeClip& clip);
  bool Load(pnc::TaskType type);
  bool Rebuild();
  std::shared_ptr<ReferenceLineInfo> Current();
  // Adds a static box on the current line. Does not rebuild.
  bool AddBoxAt(double s, double l, int id, double length, double width);
  bool PutBox(double s, double l, int id, double length, double width);
  bool PutOcc(double s, double l, double length, double width);
  void StampLaneFollow();
  const Obstacle* Find(const std::string& id);

  static double EgoS(const ReferenceLineInfo& info);
  static bool InstallCenterline(ReferenceLineInfo* info, double horizon,
                                double lateral);
  static void SetFrenetSpan(ReferenceLineInfo* info, double s0, double s1);
  static bool HasStopWall(const ReferenceLineInfo& info,
                          const std::string& prefix);
  static void ExpectSane(const SpeedData& data);
  static bool StaysBehind(const SpeedData& data, double limit_s);
  static std::pair<double, double> BoundAt(const PathBoundary& boundary,
                                           double s);
  static bool ContainsEgo(const PathBoundary& boundary, double ego_l);
  static PathBoundary WideCorridor(const ReferenceLineInfo& info,
                                   double half_width, const std::string& label);
  static PathBoundary InvertedCorridor(const ReferenceLineInfo& info);
  static void Install(ReferenceLineInfo* info, const PathBoundary& boundary);

  PipeReplay replay_;
  FrameSnapshot snapshot_;
  PipeClip clip_{};
  pnc::TaskConfig config_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_PIPE_REPLAY_H_
