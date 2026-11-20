#ifndef PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_FIXTURE_H_
#define PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_FIXTURE_H_

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/optimizers/path_optimizer/path_optimizer.h"
#include "unit/path_bound/path_bound_fixture.h"

namespace deepway {
namespace planning {
namespace test {

// Empty-road replay frame plus a PathOptimizer bound to the snapshot internal.
// TaskFactory keeps a different PlanningInternal; do not create the optimizer
// through it.
class PathOptFixture : public PathBoundFixture {
 protected:
  static constexpr double kLateralTolerance = 0.05;

  void SetUp() override {
    PathBoundFixture::SetUp();
    ASSERT_TRUE(
        PlanningTestEnv::DefaultTaskConfig(pnc::PATH_OPTIMIZER, &opt_config_));
  }

  void Follow() {
    scene_.status()->mutable_lane_change_status()->set_status(
        LaneChangeStatus::LANE_FOLLOW);
    scene_.status()->mutable_lane_change_status()->set_turn_signal(
        pnc::TurnSignal::TURN_NONE);
  }

  // Three updates so the speed median filter settles, then rebuilds the decider.
  void PrepareAtSpeed(double speed, const std::string& line = "45") {
    scene_.ClearObstacles();
    auto* loc = scene_.local_view()->localization.get();
    auto* chassis = scene_.local_view()->chassis_info.get();
    ASSERT_NE(loc, nullptr);
    ASSERT_NE(chassis, nullptr);
    loc->mutable_linear_velocity()->set_x(speed);
    chassis->mutable_vehicle_speed_info()->set_speed(speed);
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(scene_.Build());
    }
    Build();
    Follow();
    ASSERT_TRUE(Run(line)) << line;
  }

  // Clears obstacles, rebuilds, and runs PathBoundDecider on `line`.
  void Prepare(const std::string& line = "45") {
    scene_.ClearObstacles();
    Build();
    Follow();
    ASSERT_TRUE(Run(line)) << line;
  }

  std::unique_ptr<PathOptimizer> MakeOpt(bool multi_thread) {
    pnc::TaskConfig config = opt_config_;
    config.mutable_path_optimizer_config()->set_enable_multi_thread(
        multi_thread);
    config.mutable_path_optimizer_config()->set_enabled(true);
    return std::make_unique<PathOptimizer>(config, scene_.internal_ptr());
  }

  std::shared_ptr<ReferenceLineInfo> Leader() {
    for (auto& info : scene_.frame()->GetReferenceLineInfos()) {
      if (info->reference_line().id() == "9999" ||
          info->reference_line().platoon_property().type ==
              PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH) {
        return info;
      }
    }
    return nullptr;
  }

  static std::string LineIds(Frame* frame) {
    std::string ids;
    if (frame == nullptr) {
      return ids;
    }
    for (auto& info : frame->GetReferenceLineInfos()) {
      ids += info->reference_line().id();
      ids += ",";
    }
    return ids;
  }

  static double TractorWidth() {
    return pnc::TruckConfigProvider::GetConfig().tractor_config().width();
  }

  // Replaces both corridors. l_min > l_max is intentional for the negative case.
  static PathBoundary Uniform(const PathBoundary& source, double l_min,
                              double l_max, const std::string& label) {
    PathBoundary out = source;
    const std::size_t n = std::max(source.path_boundary().size(),
                                    source.obstacle_boundary().size());
    std::vector<std::pair<double, double>> samples(
        std::max<std::size_t>(n, 2), {l_min, l_max});
    out.set_lane_boundary(samples);
    out.set_obstacle_boundary(samples);
    out.set_path_boundary(samples);
    out.set_label(label);
    if (out.delta_s() < 1e-3) {
      out.set_delta_s(0.5);
    }
    return out;
  }

  // Wide synthetic corridor around the planning start, for lines PathBound
  // does not have to succeed on.
  static PathBoundary WideCorridor(const ReferenceLineInfo& info,
                                   const std::string& label) {
    pnc::SLPoint sl;
    const auto& start = info.planning_start_point().path_point();
    info.reference_line().XYToSL(pnc::Vec2d(start.x(), start.y()), &sl);
    const auto& points = info.reference_line().reference_points();
    const double s0 = points.empty() ? sl.s() : points.front().s();
    const double s1 = points.empty() ? sl.s() + 40.0 : points.back().s();
    const double start_s = std::max(s0, sl.s() - 2.0);
    const double end_s = std::min(s1, std::max(start_s + 20.0, sl.s() + 60.0));
    constexpr double kDelta = 0.5;
    const int n = std::max(2, static_cast<int>((end_s - start_s) / kDelta) + 1);
    std::vector<std::pair<double, double>> samples(n, {-6.0, 6.0});
    PathBoundary boundary(start_s, kDelta, samples, samples);
    boundary.set_label(label);
    return boundary;
  }

  static void Install(ReferenceLineInfo* info, const PathBoundary& regular,
                      const PathBoundary* fallback = nullptr) {
    auto* bounds = info->mutable_path_boundary();
    bounds->clear();
    bounds->push_back(regular);
    if (fallback != nullptr) {
      bounds->push_back(*fallback);
    }
  }

  // Frenet l stays inside the obstacle corridor; kappa is finite.
  static void ExpectFeasible(const PathData& path, const PathBoundary& corridor) {
    const auto& frenet = path.frenet_points();
    ASSERT_FALSE(frenet.empty());
    for (const auto& pt : frenet) {
      EXPECT_TRUE(std::isfinite(pt.l())) << pt.s();
      EXPECT_TRUE(std::isfinite(pt.kappa())) << pt.s();
      const auto bound = ObsBoundAt(corridor, pt.s());
      EXPECT_GE(pt.l(), bound.first - kLateralTolerance) << pt.s();
      EXPECT_LE(pt.l(), bound.second + kLateralTolerance) << pt.s();
    }
    for (const auto& pt : path.planned_path()) {
      EXPECT_TRUE(std::isfinite(pt.kappa()));
    }
  }

  // Positive delta_l moves the line left, which decreases the ego Frenet l.
  // Places the truck at a chosen Frenet l. Headings are aligned so theta error
  // stays near zero. Positive ShiftLaterally delta moves the line left.
  void SetEgoL(const std::shared_ptr<ReferenceLineInfo>& info, double desired_l) {
    const auto tractor =
        pnc::TruckStateProvider::GetTruckState().tractor_state();
    auto* line = BScene::MutableLine(info);
    auto measure = [&]() {
      pnc::SLPoint sl;
      line->XYToSL(pnc::Vec2d(tractor.x(), tractor.y()), &sl);
      return sl.l();
    };
    const double before = measure();
    ShiftLaterally(info, before - desired_l);
    auto points = line->reference_points();
    for (auto& pt : points) {
      pt.set_theta(tractor.heading());
    }
    line->set_path_points(points);
    const double after = measure();
    if (std::fabs(after - desired_l) > 0.05 &&
        std::fabs(before - desired_l) > 0.05) {
      ShiftLaterally(info, after - desired_l);
    }
  }

  void ShiftLaterally(const std::shared_ptr<ReferenceLineInfo>& info,
                      double delta_l) {
    auto* line = BScene::MutableLine(info);
    auto points = line->reference_points();
    for (auto& pt : points) {
      pt.set_x(pt.x() - std::sin(pt.theta()) * delta_l);
      pt.set_y(pt.y() + std::cos(pt.theta()) * delta_l);
    }
    line->set_path_points(points);
  }

  // Moves the reference line onto the truck so init l and heading error are ~0.
  void SnapToTruck(const std::shared_ptr<ReferenceLineInfo>& info) {
    const auto tractor =
        pnc::TruckStateProvider::GetTruckState().tractor_state();
    auto* line = BScene::MutableLine(info);
    auto shift_by = [&](double delta) {
      auto points = line->reference_points();
      for (auto& pt : points) {
        pt.set_x(pt.x() - std::sin(pt.theta()) * delta);
        pt.set_y(pt.y() + std::cos(pt.theta()) * delta);
        pt.set_theta(tractor.heading());
      }
      line->set_path_points(points);
    };
    pnc::SLPoint sl;
    line->XYToSL(pnc::Vec2d(tractor.x(), tractor.y()), &sl);
    const double first = sl.l();
    if (std::fabs(first) >= 0.02) {
      shift_by(first);
      line->XYToSL(pnc::Vec2d(tractor.x(), tractor.y()), &sl);
      if (std::fabs(sl.l()) > std::fabs(first) * 0.5) {
        shift_by(-2.0 * first);
      }
    } else {
      shift_by(0.0);
    }
    for (auto& boundary : *info->mutable_path_boundary()) {
      boundary.set_is_path_boundary_clear(true);
    }
  }

  static PathOptimizerWeights SampleWeights(const pnc::TaskConfig& config) {
    return config.path_optimizer_config().default_weights(0).weights();
  }

  static void SetKappa(const std::shared_ptr<ReferenceLineInfo>& info,
                       double kappa) {
    auto* line = BScene::MutableLine(info);
    auto points = line->reference_points();
    for (auto& pt : points) {
      pt.set_kappa(kappa);
    }
    line->set_path_points(points);
  }

  // Lane-type section wins over the scalar type inside DistanceToTurn.
  static void MarkLane(const std::shared_ptr<ReferenceLineInfo>& info,
                       pnc::LaneType type, double start_s, double end_s) {
    auto* line = BScene::MutableLine(info);
    line->set_lane_type(type);
    line->AddLaneType(start_s, end_s, type);
  }

  // A previous trajectory on the truck pose lets the stitcher clear is_replan.
  void SeedPreviousTrajectory() {
    FLAGS_enable_trajectory_stitcher = true;
    auto* view = scene_.local_view();
    if (view->HNP_status) {
      view->HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    }
    if (view->safety_output) {
      view->safety_output->set_emergency_steering_required(false);
    }
    view->safety_guardian_request.emergency_steering_required = false;
    view->safety_guardian_request.emergency_brake_required = false;
    view->master_control_time = pnc::Time::NowInSeconds();

    const auto state = pnc::TruckStateProvider::GetTruckState();
    const auto& tractor = state.tractor_state();
    const double speed = std::max(1.0, tractor.linear_velocity());
    auto* previous = scene_.internal()->mutable_publishable_trajectory();
    previous->Clear();
    previous->set_header_time(pnc::Time::NowInSeconds() - 0.2);
    for (int i = 0; i < 40; ++i) {
      const double t = -0.5 + 0.1 * i;
      pnc::TrajectoryPoint point;
      point.set_relative_time(t);
      point.set_v(speed);
      point.set_a(0.0);
      auto* path = point.mutable_path_point();
      path->set_x(tractor.x() + speed * t * std::cos(tractor.heading()));
      path->set_y(tractor.y() + speed * t * std::sin(tractor.heading()));
      path->set_theta(tractor.heading());
      path->set_kappa(0.0);
      path->set_s(speed * (t + 0.5));
      previous->AppendTrajectoryPoint(point);
    }
  }

  pnc::TaskConfig opt_config_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_FIXTURE_H_
