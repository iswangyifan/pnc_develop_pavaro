#include "support/frame_snapshot.h"

#include <list>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "common/trajectory_stitcher/trajectory_stitcher.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {
namespace test {

FrameSnapshot::FrameSnapshot() : internal_(std::make_shared<PlanningInternal>()) {
  internal_->Init();
  provider_.Start();
}

bool FrameSnapshot::Build(const LocalView& local_view) {
  if (!pnc::TruckStateProvider::Update(*local_view.localization,
                                       *local_view.chassis_info,
                                       *local_view.trailer_detection)) {
    return false;
  }
  const pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  const double now = pnc::Time::NowInSeconds();
  bool is_replan = false;
  std::string replan_reason;
  // Empty last trajectory -> reinit stitching from the current truck state.
  stitching_ = TrajectoryStitcher::ComputeStitchingTrajectory(
      truck_state, local_view.HNP_status.get(), local_view.safety_output.get(),
      local_view.safety_guardian_request,
      internal_->planning_status().lane_break_decider_status(),
      local_view.localization->global_state(), local_view.HNP_status->status(),
      now, local_view.master_control_time,
      1.0 / static_cast<double>(FLAGS_planning_loop_rate),
      internal_->mutable_publishable_trajectory(), &is_replan, &replan_reason);
  std::list<ReferenceLine> reference_lines;
  if (!provider_.CreateReferenceLines(local_view.routing, local_view.em_lanes,
                                      &reference_lines)) {
    return false;
  }
  frame_ = std::make_unique<Frame>();
  return frame_->Init(now, truck_state, reference_lines, local_view, internal_,
                      is_replan, &stitching_);
}

std::shared_ptr<ReferenceLineInfo> FrameSnapshot::ReferenceLineInfoById(
    const std::string& id) {
  if (!frame_) {
    return nullptr;
  }
  for (auto& info : frame_->GetReferenceLineInfos()) {
    if (info->reference_line().id() == id) {
      return info;
    }
  }
  return nullptr;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
