#ifndef PLANNING_TEST_SUPPORT_SCN_STAGE_H_
#define PLANNING_TEST_SUPPORT_SCN_STAGE_H_

#include <memory>

#include "common/frame/frame.h"
#include "common/local_view.h"
#include "scenarios/scenario.h"
#include "scenarios/stage.h"
#include "support/d_replay_driver.h"
#include "support/frame_snapshot.h"

namespace deepway {
namespace planning {
namespace test {

// Warmed LocalView plus a FrameSnapshot, so a test can run one scenario
// or one stage the way production constructs them.
class ScnStage {
 public:
  // Replay the L4-37376 record for `frames` cycles to warm singletons.
  bool Warm(int frames);

  LocalView* view();
  // Rebuild the frame from the current LocalView and refresh platoon command.
  bool Build();

  Frame* frame();
  std::shared_ptr<PlanningInternal> internal();

  // ScenarioFactory path. Adaptive / integrated cruise are not registered.
  std::unique_ptr<Scenario> Make(pnc::ScenarioType type);

  // Stage constructor + SetScenarioConfig, matching that scenario's CreateStage.
  std::unique_ptr<Stage> Open(pnc::StageType stage_type);

  // Frame with a valid truck state and no reference line.
  Frame* MakeEmpty();

  // Drop every lane except the center closest to the ego, then a y shift
  // stays on that lane instead of sliding a neighbor into the ego slot.
  static void KeepNearestLane(LocalView* view);
  // This frame's ego lane is the leftmost. Give the nearest right lane the
  // next higher order so the next Build treats it as the left neighbor.
  static bool PromoteNearestRightToLeft(LocalView* view);
  // Ego becomes the third order, the nearest other lane the second, and the
  // next one the first, so the next Build has a right and a right-right lane.
  static bool StackRightNeighbors(LocalView* view);
  // Shift lane-center y so the ego's |l| changes. Vehicle frame, y to the left.
  static void ShiftCenterY(LocalView* view, double dy);
  static double CurrentL(Frame* frame);
  static double EgoSpeed(Frame* frame);
  // Tractor front bumper s on the current line. 0 when the frame has no line.
  static double EgoEndS(Frame* frame);

  // reference_line() is const, the stored line is not. Lane flags are set
  // through this pointer; do not use it to replace the line.
  static ReferenceLine* MutableLine(
      const std::shared_ptr<ReferenceLineInfo>& info);

  // Push every obstacle off its lane. Ids in `keep` stay where they are.
  static void PushObstaclesOffLanes(
      Frame* frame, const std::vector<std::string>& keep = {});

  // Queue a box on `host` at (s, l) into the prediction list. along_speed
  // follows the box heading, cross_speed is to the left of the lane. The
  // frame picks it up on the next Build. The obstacle id is the decimal
  // perception id.
  static bool PlaceOnLine(LocalView* view, Frame* frame,
                          const std::shared_ptr<ReferenceLineInfo>& host,
                          int perception_id, double s, double l,
                          double along_speed, double cross_speed,
                          double heading_offset, bool is_static,
                          pnc::PerceptionObstacle::Type type);

 private:
  bool LoadConfigFor(pnc::StageType stage_type);

  DReplayDriver driver_;
  FrameSnapshot snapshot_;
  pnc::ScenarioConfig held_config_;
  std::vector<pnc::TrajectoryPoint> empty_stitching_;
  std::unique_ptr<Frame> empty_frame_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_SCN_STAGE_H_
