#ifndef PLANNING_TEST_UNIT_MCTO_COMMON_MCTO_SCENE_H_
#define PLANNING_TEST_UNIT_MCTO_COMMON_MCTO_SCENE_H_

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"
#include "tasks/deciders/eudm/eudm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.h"

namespace deepway {
namespace planning {
namespace test {

// Synthetic obstacle scene on top of a real replayed frame (L4-37376 at 42 s:
// ego at origin heading 0, ~9.6 m/s in lane 45, right lane 44 at y=-3.8,
// barrier at y=-8.3). Recorded obstacles are removed; tests add their own in
// the vehicle frame at planning start.
class MctoScene {
 public:
  struct Pose {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double v = 0.0;
  };
  using Motion = std::function<Pose(double t)>;

  struct Spec {
    std::string id;
    Pose start;
    double length = 4.8;
    double width = 1.9;
    pnc::PerceptionObstacle::Type type = pnc::PerceptionObstacle::VEHICLE;
    pnc::PerceptionObstacle::SubType sub_type = pnc::PerceptionObstacle::ST_CAR;
    bool is_static = false;
    // Lateral speed (+left) used by the default straight motion.
    double vy = 0.0;
    // Prediction length; <= 0 means perception only (no trajectory).
    double pred_time = 8.0;
    // Overrides the default constant-velocity motion when set.
    Motion motion;
    // Polygon-only obstacle (OCC) when non-empty; length/width ignored.
    std::vector<std::pair<double, double>> polygon;
  };

  static constexpr const char* kRecord = "replay/l4_37376_lc_cancel.rec.gz";

  // Warm up planning on the record, keep a private copy of its LocalView.
  bool Init(int warm_frames = 20, bool keep_recorded = false) {
    if (!runner_.Init(kRecord)) return false;
    if (runner_.Run(nullptr, warm_frames) != warm_frames) return false;
    lv_ = runner_.feeder()->local_view();
    // One build refreshes TruckStateProvider for this localization.
    if (!snapshot_.Build(lv_)) return false;
    const auto pose = pnc::TruckStateProvider::localize_pose();
    auto* pred = lv_.prediction_obstacles.get();
    if (!keep_recorded) pred->clear_prediction_obstacle();
    // Align prediction time zero with planning start and its frame with ego.
    const double now = PlanningTestEnv::SimTime();
    pred->mutable_header()->set_timestamp_sec(now);
    pred->mutable_header()->set_lidar_timestamp(
        static_cast<uint64_t>(std::llround(now * 1e9)));
    if (!keep_recorded) {
      pred->mutable_localization_pose()->set_x(pose.x);
      pred->mutable_localization_pose()->set_y(pose.y);
      pred->mutable_localization_pose()->set_theta(pose.heading);
    }
    return true;
  }

  // Straight constant-velocity motion with optional lateral speed.
  static Motion Straight(const Pose& p0, double vy) {
    return [p0, vy](double t) {
      Pose p = p0;
      p.x += p0.v * std::cos(p0.theta) * t - vy * std::sin(p0.theta) * t;
      p.y += p0.v * std::sin(p0.theta) * t + vy * std::cos(p0.theta) * t;
      return p;
    };
  }

  void Add(const Spec& spec) {
    auto* po = lv_.prediction_obstacles->add_prediction_obstacle();
    auto* p = po->mutable_perception_obstacle();
    p->set_id(std::stoi(spec.id));
    p->mutable_position()->set_x(spec.start.x);
    p->mutable_position()->set_y(spec.start.y);
    p->mutable_position()->set_z(0.0);
    p->set_heading(spec.start.theta);
    const double c = std::cos(spec.start.theta);
    const double s = std::sin(spec.start.theta);
    p->mutable_velocity()->set_x(spec.start.v * c - spec.vy * s);
    p->mutable_velocity()->set_y(spec.start.v * s + spec.vy * c);
    p->mutable_velocity()->set_z(0.0);
    p->mutable_acceleration()->set_x(0.0);
    p->mutable_acceleration()->set_y(0.0);
    p->mutable_acceleration()->set_z(0.0);
    p->set_type(spec.type);
    p->set_sub_type(spec.sub_type);
    p->set_is_debug_obstacle(1);
    p->set_whole_ass_status(0);
    if (spec.polygon.empty()) {
      p->set_length(spec.length);
      p->set_width(spec.width);
      p->set_height(1.5);
      const double hl = 0.5 * spec.length;
      const double hw = 0.5 * spec.width;
      for (const auto& d : {std::make_pair(hl, hw), std::make_pair(-hl, hw),
                            std::make_pair(-hl, -hw), std::make_pair(hl, -hw)}) {
        auto* q = p->add_polygon_point();
        q->set_x(spec.start.x + d.first * c - d.second * s);
        q->set_y(spec.start.y + d.first * s + d.second * c);
        q->set_z(0.0);
      }
    } else {
      p->set_length(0.0);
      p->set_width(0.0);
      p->set_height(0.0);
      for (const auto& d : spec.polygon) {
        auto* q = p->add_polygon_point();
        q->set_x(d.first);
        q->set_y(d.second);
        q->set_z(0.0);
      }
    }
    po->set_is_static(spec.is_static);
    if (spec.pred_time <= 0.0) return;
    const Motion motion =
        spec.motion ? spec.motion : Straight(spec.start, spec.vy);
    auto* traj = po->add_prediction_trajectory();
    traj->set_probability(1.0);
    for (double t = 0.0; t <= spec.pred_time + 1e-6; t += 0.1) {
      const Pose q = motion(t);
      auto* pt = traj->mutable_trajectory()->add_trajectory_point();
      pt->mutable_path_point()->set_x(q.x);
      pt->mutable_path_point()->set_y(q.y);
      pt->mutable_path_point()->set_z(0.0);
      pt->mutable_path_point()->set_theta(q.theta);
      pt->mutable_path_point()->set_kappa(0.0);
      pt->set_v(q.v);
      pt->set_a(0.0);
      pt->set_relative_time(t);
    }
  }

  static std::string ApproachKeyFor(const std::string& ref,
                                    const std::string& obs) {
    return ObstacleDecider::ApproachKey(ref, obs);
  }
  // Drops all synthetic obstacles (scene can be rebuilt in the same test).
  void Clear() { lv_.prediction_obstacles->clear_prediction_obstacle(); }

  // Convenience: vehicle at (x, y) moving along +x at v.
  void AddVehicle(const std::string& id, double x, double y, double v,
                  double vy = 0.0, double length = 4.8, double width = 1.9) {
    Spec spec;
    spec.id = id;
    spec.start = {x, y, 0.0, v};
    spec.vy = vy;
    spec.length = length;
    spec.width = width;
    Add(spec);
  }

  bool Build() {
    if (!snapshot_.Build(lv_)) return false;
    snapshot_.internal()
        ->mutable_planning_status()
        ->mutable_scenario_status()
        ->set_scenario_type(pnc::ScenarioType::PLATOON);
    return true;
  }

  // Seed along +x from the ego start at speed v (+ constant accel a),
  // lateral offset y(t).
  std::vector<State> Seed(double v, double a = 0.0,
                          const std::function<double(double)>& y_of_t =
                              nullptr) const {
    const int n = Horizon();
    const double dt = Dt();
    std::vector<State> x(n + 1);
    double s = 0.0;
    double vk = v;
    for (int i = 0; i <= n; ++i) {
      const double t = i * dt;
      const double y = y_of_t ? y_of_t(t) : 0.0;
      x[i] << s, y, 0.0, vk;
      s += vk * dt + 0.5 * a * dt * dt;
      vk = std::max(0.0, vk + a * dt);
    }
    for (int i = 0; i <= n; ++i) {
      const int j = std::min(i + 1, n);
      const int k = std::max(i - 1, 0);
      const double dx = x[j](0) - x[k](0);
      const double dy = x[j](1) - x[k](1);
      if (std::hypot(dx, dy) > 1e-6) x[i](2) = std::atan2(dy, dx);
    }
    return x;
  }

  static pnc::TaskConfig MctoTaskConfig() {
    pnc::TaskConfig config;
    PlanningTestEnv::DefaultTaskConfig(pnc::MULTI_CANDI_TRAJ_OPTIMIZER, &config);
    config.mutable_multi_candi_traj_optimizer_config()->set_enabled(true);
    return config;
  }
  static MultiCandiTrajOptimizerConfig MctoConfig() {
    return MctoTaskConfig().multi_candi_traj_optimizer_config();
  }
  static int Horizon() { return MctoConfig().horizon(); }
  static double Dt() { return MctoConfig().time_step(); }

  // Result of building one candidate's constraints.
  struct Built {
    std::map<std::string, ConstraintProjection::ObstacleBoundInfo> treat;
    std::vector<std::string> stop_ids;
    std::vector<std::string> slow;
    bool has(const std::string& id) const { return treat.count(id) > 0; }
    ObstacleTreatment::Action action(const std::string& id) const {
      return treat.at(id).action;
    }
    ObstacleTreatment::Reason reason(const std::string& id) const {
      return treat.at(id).reason;
    }
  };

  // Cross-frame inputs to the decider.
  ClosingVehicles closing;
  ApproachingVehicles approaching;
  TrackAges ages;
  SlowOvertakers prev_slow;

  // Runs selector + decider + walls for a seed on a reference line; the
  // projection stays alive in projection() for further checks.
  Built Constrain(std::shared_ptr<ReferenceLineInfo> ref,
                  const std::vector<State>& seed,
                  const EudmScenario* scenario = nullptr,
                  bool allow_cross_lane = true) {
    proj_ = std::make_unique<ConstraintProjection>();
    proj_->Init(MctoConfig());
    proj_->SetEudmDecision(scenario, allow_cross_lane);
    proj_->SetClosingVehicles(&closing);
    proj_->SetApproachingVehicles(&approaching);
    proj_->SetTrackAges(&ages);
    proj_->SetSlowOvertakers(&prev_slow);
    Built out;
    proj_->CollectObstacles(frame(), ref, seed);
    proj_->BuildStepConstraints(frame(), ref, seed);
    for (const auto& b : proj_->GetObstacleBounds()) {
      out.treat[b.obstacle_id] = b;
    }
    out.stop_ids = proj_->stop_ids();
    out.slow = proj_->slow_overtakers();
    return out;
  }

  // Same steering / braking limits ConstraintProjection::Init derives.
  static double KappaMax() {
    const auto& tc = pnc::TruckConfigProvider::GetConfig().tractor_config();
    const double steer_limit = 950.0 / 180.0 * M_PI / tc.steer_ratio();
    return std::tan(steer_limit) / tc.wheel_base();
  }
  static double BrakeJerk() {
    return FLAGS_comfortable_longitudinal_jerk_lower_bound < 0.0
               ? FLAGS_comfortable_longitudinal_jerk_lower_bound
               : -std::numeric_limits<double>::infinity();
  }
  static double MaxDecel() {
    return -(FLAGS_longitudinal_acceleration_lower_bound - 0.5);
  }

  // Full treatment per obstacle, mirroring BuildStepConstraints up to the
  // decision. walls(), road(), steps() stay valid until the next call.
  std::map<std::string, ObstacleTreatment> Decide(
      std::shared_ptr<ReferenceLineInfo> ref, const std::vector<State>& seed,
      const EudmScenario* scenario = nullptr, bool allow_cross_lane = true) {
    const auto cfg = MctoConfig();
    walls_ = std::make_unique<ObstacleWalls>();
    walls_->Init(cfg, KappaMax());
    walls_->SetEudmScenario(scenario);
    walls_->CollectObstacles(frame(), ref, seed);
    decider_ = std::make_unique<ObstacleDecider>();
    decider_->Init(cfg, BrakeJerk(), MaxDecel());
    decider_->SetClosingVehicles(&closing);
    decider_->SetApproachingVehicles(&approaching);
    decider_->SetTrackAges(&ages);
    decider_->SetSlowOvertakers(&prev_slow);
    decider_->PrepareBrakeProfiles(std::max(0.0, seed[0](3)),
                                   frame()->planning_start_point().a());
    walls_->BuildCollisionPolygons(seed);
    walls_->MarkSqueezing(frame(), seed);
    road_ = std::make_unique<RoadCorridor>();
    road_->Init(cfg);
    road_->SetEudmDecision(scenario != nullptr, allow_cross_lane);
    road_->Reset();
    steps_.assign(cfg.horizon() + 1, StepWalls());
    road_->Build(frame(), ref, seed, &steps_);
    ObstacleDecider::Context ctx;
    ctx.road = road_.get();
    ctx.walls = &steps_;
    ctx.ego_geo = &walls_->ego_geo();
    ctx.pred_t0 = walls_->pred_t0();
    decider_->SetContext(ctx);
    Eigen::MatrixXd tx(1, cfg.horizon() + 1), ty(1, cfg.horizon() + 1);
    for (int i = 0; i <= cfg.horizon(); ++i) {
      tx(0, i) = std::cos(seed[i](2));
      ty(0, i) = std::sin(seed[i](2));
    }
    std::map<std::string, ObstacleTreatment> out;
    for (auto& obs : walls_->obstacles()) {
      obs.treatment =
          decider_->DecideTreatment(frame(), ref, obs, seed, tx, ty);
      out[obs.obstacle_ptr->id()] = obs.treatment;
    }
    return out;
  }
  ObstacleWalls* walls() { return walls_.get(); }
  RoadCorridor* road() { return road_.get(); }
  std::vector<StepWalls>& steps() { return steps_; }
  ConstraintObstacle* Selected(const std::string& id) {
    for (auto& o : walls_->obstacles()) {
      if (o.obstacle_ptr->id() == id) return &o;
    }
    return nullptr;
  }

  // Ego lane reference line (has lane markings), and the leader line 9999.
  std::shared_ptr<ReferenceLineInfo> EgoLane() {
    return snapshot_.ReferenceLineInfoById(frame()->ego_lane_id());
  }
  std::shared_ptr<ReferenceLineInfo> Line(const std::string& id) {
    return snapshot_.ReferenceLineInfoById(id);
  }

  // Runs EUDM then MCTO on the prioritized (leader) line like the stage.
  bool RunEudm() {
    pnc::TaskConfig config;
    if (!PlanningTestEnv::DefaultTaskConfig(pnc::EUDM, &config)) return false;
    config.mutable_eudm_config()->set_enabled(true);
    EUDM eudm(config, snapshot_.internal());
    eudm.Init(config);
    return eudm.Process(StageLine(), frame());
  }
  std::shared_ptr<ReferenceLineInfo> StageLine() {
    auto prio = frame()->GetPrioritizedReferenceLineInfos();
    if (!prio.empty()) return prio.front();
    auto leader = frame()->GetPlatoonLeaderReferenceLineInfo();
    if (leader) return leader;
    return EgoLane();
  }
  MultiCandiTrajOptimizer* Mcto(const pnc::TaskConfig& config) {
    mcto_ = std::make_unique<MultiCandiTrajOptimizer>(config,
                                                       snapshot_.internal());
    mcto_->Init(config);
    return mcto_.get();
  }
  MultiCandiTrajOptimizer* Mcto() { return Mcto(MctoTaskConfig()); }

  Frame* frame() { return snapshot_.frame(); }
  LocalView& local_view() { return lv_; }
  PlanningReplayRunner& runner() { return runner_; }
  FrameSnapshot& snapshot() { return snapshot_; }
  ConstraintProjection* projection() { return proj_.get(); }

 private:
  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  LocalView lv_;
  std::unique_ptr<ConstraintProjection> proj_;
  std::unique_ptr<MultiCandiTrajOptimizer> mcto_;
  std::unique_ptr<ObstacleWalls> walls_;
  std::unique_ptr<ObstacleDecider> decider_;
  std::unique_ptr<RoadCorridor> road_;
  std::vector<StepWalls> steps_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_MCTO_COMMON_MCTO_SCENE_H_
