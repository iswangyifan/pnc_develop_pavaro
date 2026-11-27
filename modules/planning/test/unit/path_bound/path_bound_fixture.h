#ifndef PLANNING_TEST_UNIT_PATH_BOUND_PATH_BOUND_FIXTURE_H_
#define PLANNING_TEST_UNIT_PATH_BOUND_PATH_BOUND_FIXTURE_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "pnc_map/reference_line.h"
#include "support/b_scene.h"
#include "support/planning_test_env.h"
#include "tasks/deciders/path_bound_decider/path_bound_decider.h"

namespace deepway {
namespace planning {
namespace test {

// Replay frame (ego lane "45", right neighbour "44") with an editable scene.
class PathBoundFixture : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scene_.Init());
    ASSERT_TRUE(
        PlanningTestEnv::DefaultTaskConfig(pnc::PATH_BOUND_DECIDER, &config_));
  }

  // Rebuilds the frame and (re)creates the decider.
  void Build() {
    ASSERT_TRUE(scene_.Build());
    decider_ = std::make_unique<PathBoundDecider>(config_, scene_.internal_ptr());
  }

  bool Run(const std::string& line_id = "45") {
    auto info = scene_.Line(line_id);
    if (info == nullptr || decider_ == nullptr) {
      return false;
    }
    info->mutable_path_boundary()->clear();
    return decider_->Process(info, scene_.frame());
  }

  const PathBoundary* Regular(const std::string& line_id = "45") {
    return Find(line_id, "regular");
  }
  const PathBoundary* Fallback(const std::string& line_id = "45") {
    return Find(line_id, "fallback");
  }
  const PathBoundary* Find(const std::string& line_id, const std::string& label) {
    auto info = scene_.Line(line_id);
    if (info == nullptr) {
      return nullptr;
    }
    for (const auto& pb : info->path_boundary()) {
      if (pb.label() == label) {
        return &pb;
      }
    }
    return nullptr;
  }

  // Obstacle boundary (l_min, l_max) at the point nearest to s.
  static std::pair<double, double> ObsBoundAt(const PathBoundary& pb, double s) {
    const int n = static_cast<int>(pb.obstacle_boundary().size());
    int idx = static_cast<int>(std::lround((s - pb.start_s()) / pb.delta_s()));
    idx = std::max(0, std::min(idx, n - 1));
    return pb.obstacle_boundary()[idx];
  }
  static std::pair<double, double> LaneBoundAt(const PathBoundary& pb, double s) {
    const int n = static_cast<int>(pb.lane_boundary().size());
    int idx = static_cast<int>(std::lround((s - pb.start_s()) / pb.delta_s()));
    idx = std::max(0, std::min(idx, n - 1));
    return pb.lane_boundary()[idx];
  }
  static double EndS(const PathBoundary& pb) {
    return pb.start_s() + pb.delta_s() * (pb.obstacle_boundary().size() - 1);
  }
  static double WidthAt(const PathBoundary& pb, double s) {
    const auto b = ObsBoundAt(pb, s);
    return b.second - b.first;
  }
  static double LaneWidthAt(const PathBoundary& pb, double s) {
    const auto b = LaneBoundAt(pb, s);
    return b.second - b.first;
  }

  // How far `now` moved inward from `open` at s. Positive is a pull-in.
  static double LeftPull(const PathBoundary& open, const PathBoundary& now,
                         double s) {
    return ObsBoundAt(open, s).second - ObsBoundAt(now, s).second;
  }
  static double RightPull(const PathBoundary& open, const PathBoundary& now,
                          double s) {
    return ObsBoundAt(now, s).first - ObsBoundAt(open, s).first;
  }

  // Largest inward move of one lane-bound edge over the whole horizon.
  static double MaxLaneEdgeInward(const PathBoundary& open,
                                  const PathBoundary& now, bool left_edge) {
    const int n = static_cast<int>(now.lane_boundary().size());
    double best = -1e9;
    for (int i = 0; i < n; i += 2) {
      const double s = now.start_s() + i * now.delta_s();
      const auto a = LaneBoundAt(open, s);
      const auto b = LaneBoundAt(now, s);
      const double inward = left_edge ? (a.second - b.second) : (b.first - a.first);
      best = std::max(best, inward);
    }
    return best;
  }

  // Copy before the next Build(); the frame that owns the pointer is replaced.
  static PathBoundary Saved(const PathBoundary* pb) {
    return pb == nullptr ? PathBoundary() : *pb;
  }

  static double Debug1(const PlanningInternal& internal, const std::string& key) {
    const auto& values = internal.debug_info().name_value1();
    const auto it = values.find(key);
    return it == values.end() ? 0.0 : it->second;
  }

  // Ego s on a replay line. Call after Build().
  double EgoS(const std::string& line_id = "45") {
    auto info = scene_.Line(line_id);
    if (info == nullptr) {
      ADD_FAILURE() << "Build the scene before querying ego s: " << line_id;
      return std::numeric_limits<double>::quiet_NaN();
    }
    pnc::SLPoint sl;
    const auto& p = info->planning_start_point().path_point();
    if (!info->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl)) {
      ADD_FAILURE() << "Failed to project ego onto " << line_id;
      return std::numeric_limits<double>::quiet_NaN();
    }
    return sl.s();
  }

  // Lane half-widths at s. Falls back to a nominal highway lane.
  std::pair<double, double> LaneHalf(const std::string& line_id, double s) {
    double left = 1.875;
    double right = 1.875;
    auto info = scene_.Line(line_id);
    if (info != nullptr) {
      info->reference_line().GetLaneWidth(s, &left, &right);
    }
    return {left, right};
  }

  // Box on an existing line. speed > 0 and is_static false makes it dynamic.
  void AddOnLine(const std::string& line_id, double s, double l, int id,
                 double length, double width, double speed, bool is_static,
                 pnc::PerceptionObstacle::Type type,
                 pnc::PerceptionObstacle::SubType sub_type) {
    auto info = scene_.Line(line_id);
    ASSERT_NE(info, nullptr);
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    ASSERT_TRUE(info->reference_line().SLToXY(sl, &xy));
    BScene::Obs obs;
    obs.id = id;
    obs.x = xy.x();
    obs.y = xy.y();
    obs.heading = info->reference_line().GetReferencePoint(s).theta();
    obs.length = length;
    obs.width = width;
    obs.speed = speed;
    obs.is_static = is_static;
    obs.type = type;
    obs.sub_type = sub_type;
    scene_.AddObstacle(obs);
  }

  // Box on lane "45". The line must already exist (Build once first).
  void AddBox(double s, double l, int id, double length, double width) {
    AddOnLine("45", s, l, id, length, width, 0.0, true,
              pnc::PerceptionObstacle::VEHICLE,
              pnc::PerceptionObstacle::ST_CAR);
  }

  // Polygon-only OCC strip centered at (s, l) on lane "45".
  void AddOccAt(double s, double l, double length, double width) {
    auto info = scene_.Line("45");
    const double hl = length * 0.5;
    const double hw = width * 0.5;
    // (-s,-l), (-s,+l), (+s,+l), (+s,-l): a ring around the center.
    const double ds[4] = {-hl, -hl, hl, hl};
    const double dl[4] = {-hw, hw, hw, -hw};
    std::vector<std::pair<double, double>> corners;
    for (int i = 0; i < 4; ++i) {
      pnc::SLPoint sl;
      sl.set_s(s + ds[i]);
      sl.set_l(l + dl[i]);
      pnc::Vec2d xy;
      info->reference_line().SLToXY(sl, &xy);
      corners.emplace_back(xy.x(), xy.y());
    }
    scene_.AddOcc(corners);
  }

  // Rebuilds the frame without replacing the decider, so temporal state survives.
  void RebuildKeepingDecider() { ASSERT_TRUE(scene_.Build()); }

  void SetEgoSpeed(double speed_mps) {
    auto* view = scene_.local_view();
    view->localization->mutable_linear_velocity()->set_x(speed_mps);
    view->localization->mutable_linear_velocity()->set_y(0.0);
    view->localization->mutable_linear_acceleration()->set_x(0.0);
    view->chassis_info->mutable_vehicle_speed_info()->set_speed(speed_mps);
  }

  // Three Builds flush TruckStateProvider's 3-sample speed median.
  void PrimeEgoSpeed(double speed_mps) {
    SetEgoSpeed(speed_mps);
    for (int i = 0; i < 3; ++i) {
      Build();
    }
  }

  // Same median flush, but the decider object is kept.
  void FlushEgoSpeed(double speed_mps) {
    SetEgoSpeed(speed_mps);
    for (int i = 0; i < 3; ++i) {
      RebuildKeepingDecider();
    }
  }

  // Curb polylines on every reference line, expressed on line "9999".
  // left_l > 0 and right_l < 0 each enable that side. Relative s is on 9999.
  void InstallTollGateCurbSpan(double left_l, double right_l,
                               double rel_begin, double rel_end) {
    auto target = scene_.Line("9999");
    const double ego_s = EgoS("9999");
    auto data = std::make_shared<TollGateAvmRoadBoundaryData>();
    auto add_side = [&](double rel, double l,
                        std::vector<TollGateAvmRoadBoundaryPoint>* side) {
      pnc::SLPoint sl;
      sl.set_s(ego_s + rel);
      sl.set_l(l);
      pnc::Vec2d xy;
      if (!target->reference_line().SLToXY(sl, &xy)) {
        return;
      }
      TollGateAvmRoadBoundaryPoint point;
      point.relative_s = rel;
      point.xy = xy;
      point.type = pnc::ROAD_BOUNDARY_TYPE_CURB;
      side->push_back(point);
    };
    for (double rel = rel_begin; rel <= rel_end; rel += 1.0) {
      if (left_l > 0.0) {
        add_side(rel, left_l, &data->left_boundary);
      }
      if (right_l < 0.0) {
        add_side(rel, right_l, &data->right_boundary);
      }
    }
    for (const auto& info : scene_.frame()->GetReferenceLineInfos()) {
      BScene::MutableLine(info)->SetTollGateAvmRoadBoundary(data);
    }
  }

  void InstallTollGateCurbs(double half_width) {
    InstallTollGateCurbSpan(half_width, -half_width, -1.0, 14.0);
  }

  // One sample per relative s. Points must be given in increasing s.
  void InstallTollGateCurbPoints(
      const std::vector<std::tuple<double, double, double>>& samples) {
    auto target = scene_.Line("9999");
    const double ego_s = EgoS("9999");
    auto data = std::make_shared<TollGateAvmRoadBoundaryData>();
    for (const auto& sample : samples) {
      const double rel = std::get<0>(sample);
      const double left_l = std::get<1>(sample);
      const double right_l = std::get<2>(sample);
      auto add_side = [&](double l,
                          std::vector<TollGateAvmRoadBoundaryPoint>* side) {
        pnc::SLPoint sl;
        sl.set_s(ego_s + rel);
        sl.set_l(l);
        pnc::Vec2d xy;
        if (!target->reference_line().SLToXY(sl, &xy)) {
          return;
        }
        TollGateAvmRoadBoundaryPoint point;
        point.relative_s = rel;
        point.xy = xy;
        point.type = pnc::ROAD_BOUNDARY_TYPE_CURB;
        side->push_back(point);
      };
      if (left_l > 0.0) {
        add_side(left_l, &data->left_boundary);
      }
      if (right_l < 0.0) {
        add_side(right_l, &data->right_boundary);
      }
    }
    for (const auto& info : scene_.frame()->GetReferenceLineInfos()) {
      BScene::MutableLine(info)->SetTollGateAvmRoadBoundary(data);
    }
  }

  // Shift the replay pose forward by ds metres. Call RebuildKeepingDecider
  // afterwards so the frame picks the new position up.
  void NudgeEgoForward(double ds) {
    auto loc = scene_.local_view()->localization;
    const double heading = loc->heading();
    loc->mutable_position()->set_x(loc->position().x() + ds * std::cos(heading));
    loc->mutable_position()->set_y(loc->position().y() + ds * std::sin(heading));
  }

  // Shift the replay pose to the left by dl metres (negative goes right).
  void NudgeEgoSideways(double dl) {
    auto loc = scene_.local_view()->localization;
    const double heading = loc->heading();
    loc->mutable_position()->set_x(loc->position().x() - dl * std::sin(heading));
    loc->mutable_position()->set_y(loc->position().y() + dl * std::cos(heading));
  }

  BScene scene_;
  pnc::TaskConfig config_;
  std::unique_ptr<PathBoundDecider> decider_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_PATH_BOUND_PATH_BOUND_FIXTURE_H_
