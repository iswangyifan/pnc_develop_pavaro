#ifndef PLANNING_TEST_SUPPORT_PAT2_FRAME_H_
#define PLANNING_TEST_SUPPORT_PAT2_FRAME_H_

#include <cmath>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "pnc_map/reference_line.h"
#include "support/d_scene.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Warmed L4-37376 frame. Tests edit the feeder LocalView, then either rebuild
// the recorded reference lines or pass their own lines into Frame::Init.
class Pat2Replay : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(runner_.Init("replay/l4_37376_lc_cancel.rec.gz"));
    // One recorded frame is enough to fill LocalView and the thread pool.
    ASSERT_EQ(runner_.Run(nullptr, 1), 1);
    internal_ = std::make_shared<PlanningInternal>();
    internal_->Init();
  }

  LocalView* view() { return runner_.feeder()->mutable_local_view(); }

  bool BuildSnapshot() { return snapshot_.Build(runner_.feeder()->local_view()); }

  // Reference line from `from` through `to`, extended both ways. Point s matches
  // the polyline length so XYToSL and reference_points().s() share an origin.
  static ReferenceLine LineAlong(const std::string& id, const pnc::Vec2d& from,
                                 const pnc::Vec2d& to, double back, double ahead,
                                 double step) {
    pnc::Vec2d delta = to - from;
    if (delta.Length() < 1e-3) {
      delta = pnc::Vec2d(1.0, 0.0);
    }
    delta.Normalize();
    const pnc::Vec2d start = from - delta * back;
    const double total = back + (to - from).Length() + ahead;
    const double heading = std::atan2(delta.y(), delta.x());
    std::vector<pnc::PathPoint> points;
    for (double dist = 0.0; dist <= total + 1e-6; dist += step) {
      const pnc::Vec2d xy = start + delta * dist;
      pnc::PathPoint point;
      point.set_x(xy.x());
      point.set_y(xy.y());
      point.set_theta(heading);
      point.set_s(dist);
      points.push_back(point);
    }
    ReferenceLine line;
    line.set_path_points(points);
    line.set_id(id);
    line.set_lane_width(3.75);
    line.set_left_road_width(8.0);
    line.set_right_road_width(8.0);
    line.set_lane_type(pnc::LaneType::LAT_NORMA);
    line.set_left_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
    line.set_right_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
    return line;
  }

  static pnc::Vec2d TruckXy() {
    const auto tractor = pnc::TruckStateProvider::GetTruckState().tractor_state();
    return pnc::Vec2d(tractor.x(), tractor.y());
  }

  // Keep added obstacles in the same frame as the truck (identity propagate).
  static void SyncPredictionPose(LocalView* view) {
    const auto pose = pnc::TruckStateProvider::localize_pose();
    auto* loc = view->prediction_obstacles->mutable_localization_pose();
    loc->set_x(pose.x);
    loc->set_y(pose.y);
    loc->set_theta(pose.heading);
  }

  bool OpenFrame(std::list<ReferenceLine> lines) {
    const LocalView& local_view = runner_.feeder()->local_view();
    if (!pnc::TruckStateProvider::Update(*local_view.localization,
                                         *local_view.chassis_info,
                                         *local_view.trailer_detection)) {
      return false;
    }
    const pnc::TruckState truck = pnc::TruckStateProvider::GetTruckState();
    stitching_.clear();
    pnc::TrajectoryPoint point;
    point.mutable_path_point()->set_x(truck.tractor_state().x());
    point.mutable_path_point()->set_y(truck.tractor_state().y());
    point.mutable_path_point()->set_theta(truck.tractor_state().heading());
    point.set_v(truck.tractor_state().linear_velocity());
    stitching_.push_back(point);
    frame_ = std::make_unique<Frame>();
    return frame_->Init(pnc::Time::NowInSeconds(), truck, lines, local_view,
                        internal_, true, &stitching_);
  }

  const JoinPlatoonStatus& Join() const {
    return internal_->planning_status().platooning_status().join_platoon_status();
  }

  static pnc::ScenarioType ScenarioOf(const std::shared_ptr<PlanningInternal>& internal) {
    return internal->planning_status().scenario_status().scenario_type();
  }

  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  std::shared_ptr<PlanningInternal> internal_;
  std::unique_ptr<Frame> frame_;
  std::vector<pnc::TrajectoryPoint> stitching_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_PAT2_FRAME_H_
