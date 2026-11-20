#ifndef PLANNING_TEST_SUPPORT_FRAME_SNAPSHOT_H_
#define PLANNING_TEST_SUPPORT_FRAME_SNAPSHOT_H_

#include <memory>
#include <vector>

#include "common/frame/frame.h"
#include "common/local_view.h"
#include "common/planning_internal/planning_internal.h"
#include "pnc_map/reference_line_provider.h"

namespace deepway {
namespace planning {
namespace test {

// Builds a Frame from a LocalView the same way Planning::Process does, so a
// single task can be run on it. Cross-frame singletons (LeadVehicle,
// PatternFsm, ...) keep whatever state a preceding replay left.
class FrameSnapshot {
 public:
  FrameSnapshot();

  // Copies local_view; tests may edit it (e.g. add obstacles) before Build.
  bool Build(const LocalView& local_view);

  Frame* frame() { return frame_.get(); }
  const std::shared_ptr<PlanningInternal>& internal() const { return internal_; }
  // First reference line info with the given id; nullptr if absent.
  std::shared_ptr<ReferenceLineInfo> ReferenceLineInfoById(const std::string& id);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  ReferenceLineProvider provider_;
  std::unique_ptr<Frame> frame_;
  std::vector<pnc::TrajectoryPoint> stitching_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_FRAME_SNAPSHOT_H_
