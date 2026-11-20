#ifndef PLANNING_TEST_UNIT_MCTO_PIPELINE_MCTO_TASK_HARNESS_H_
#define PLANNING_TEST_UNIT_MCTO_PIPELINE_MCTO_TASK_HARNESS_H_

#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"
#include "tasks/deciders/eudm/eudm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.h"

namespace deepway {
namespace planning {
namespace test {

// Replays a record to warm up singletons, snapshots one frame and runs
// EUDM + MCTO on it as the platoon stage does.
class MctoTaskHarness {
 public:
  bool Warmup(const std::string& record, int frames) {
    if (!runner_.Init(record)) return false;
    return runner_.Run(nullptr, frames) == frames;
  }
  // Snapshot current LocalView (optionally edited first).
  bool Snapshot() {
    if (!snapshot_.Build(runner_.feeder()->local_view())) return false;
    snapshot_.internal()
        ->mutable_planning_status()
        ->mutable_scenario_status()
        ->set_scenario_type(pnc::ScenarioType::PLATOON);
    ref_ = PickReference();
    return ref_ != nullptr;
  }
  std::shared_ptr<ReferenceLineInfo> PickReference() {
    auto prio = snapshot_.frame()->GetPrioritizedReferenceLineInfos();
    if (!prio.empty()) return prio.front();
    auto leader = snapshot_.frame()->GetPlatoonLeaderReferenceLineInfo();
    if (leader) return leader;
    auto all = snapshot_.frame()->GetReferenceLineInfos();
    return all.empty() ? nullptr : all.front();
  }
  static bool EudmConfig(pnc::TaskConfig* config) {
    if (!PlanningTestEnv::DefaultTaskConfig(pnc::EUDM, config)) return false;
    config->mutable_eudm_config()->set_enabled(true);
    return true;
  }
  static bool MctoConfig(pnc::TaskConfig* config) {
    if (!PlanningTestEnv::DefaultTaskConfig(pnc::MULTI_CANDI_TRAJ_OPTIMIZER,
                                            config)) {
      return false;
    }
    config->mutable_multi_candi_traj_optimizer_config()->set_enabled(true);
    return true;
  }
  bool RunEudm() {
    pnc::TaskConfig config;
    if (!EudmConfig(&config)) return false;
    EUDM eudm(config, snapshot_.internal());
    eudm.Init(config);
    return eudm.Process(ref_, snapshot_.frame());
  }
  // MCTO instance persists across RunMcto calls (cross-frame state).
  bool InitMcto(const pnc::TaskConfig& config) {
    mcto_ = std::make_unique<MultiCandiTrajOptimizer>(config,
                                                       snapshot_.internal());
    mcto_->Init(config);
    return true;
  }
  bool RunMcto() { return mcto_->Process(ref_, snapshot_.frame()); }

  PlanningReplayRunner& runner() { return runner_; }
  FrameSnapshot& snapshot() { return snapshot_; }
  Frame* frame() { return snapshot_.frame(); }
  std::shared_ptr<ReferenceLineInfo> ref() { return ref_; }
  MultiCandiTrajOptimizer* mcto() { return mcto_.get(); }

 private:
  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  std::shared_ptr<ReferenceLineInfo> ref_;
  std::unique_ptr<MultiCandiTrajOptimizer> mcto_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_MCTO_PIPELINE_MCTO_TASK_HARNESS_H_
