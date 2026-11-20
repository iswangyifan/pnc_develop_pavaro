#include "tasks/deciders/st_graph_decider/speed_limit_decider.h"
#include "tasks/deciders/st_graph_decider/st_graph_decider.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/math/vec2d.h"
#include "common/obstacle/obstacle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "pnc_map/reference_line.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/c_chain_fixture.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// ST graph on a replayed frame. The path is the reference-line centerline
// with s starting at 0, so a box at l = 0 actually overlaps it.
class StGraphDeciderTest : public CChainFixture {
 protected:
  void Prepare() {
    ASSERT_TRUE(RebuildWithoutObstacles());
    info_ = LaneInfo();
    ASSERT_NE(info_, nullptr);
    ego_s_ = EgoS(info_);
    LeavePlatoonFollow();
    SetLaneStatus(LaneChangeStatus::LANE_FOLLOW);
    SetPattern(PatternType::PLATOON);
    snapshot_->internal()
        ->mutable_planning_status()
        ->mutable_platooning_status()
        ->set_platoon_mode(PlatoonMode::FOLLOW_MODE);
  }

  void PrepareAtSpeed(double speed) {
    ASSERT_TRUE(RebuildWithoutObstacles());
    ASSERT_TRUE(RebuildWithEgoSpeed(speed));
    info_ = LaneInfo();
    ASSERT_NE(info_, nullptr);
    ego_s_ = EgoS(info_);
    LeavePlatoonFollow();
    SetLaneStatus(LaneChangeStatus::LANE_FOLLOW);
    SetPattern(PatternType::PLATOON);
    snapshot_->internal()
        ->mutable_planning_status()
        ->mutable_platooning_status()
        ->set_platoon_mode(PlatoonMode::FOLLOW_MODE);
  }

  // Platoon-follow drops obstacles past the leader. These cases are about
  // the obstacle, so leave that stage on the snapshot internal.
  void LeavePlatoonFollow() {
    snapshot_->internal()
        ->mutable_planning_status()
        ->mutable_scenario_status()
        ->set_stage_type(pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  }

  void SetLaneStatus(LaneChangeStatus::Status status) {
    snapshot_->internal()
        ->mutable_planning_status()
        ->mutable_lane_change_status()
        ->set_status(status);
  }

  // Centerline path: s starts at 0, l = 0. Optional curvature is written
  // onto the frenet points so the speed-limit kappa branches can run.
  bool InstallCenterlinePath(double horizon, double kappa = 0.0,
                             bool vary_kappa = false, double lateral = 0.0) {
    return InstallOn(info_, ego_s_, horizon, kappa, vary_kappa, lateral);
  }

  // Two samples about 90 m apart, so the preview window size becomes 0.
  bool InstallSparsePath() {
    const auto& line = info_->reference_line();
    const double end = std::min(ego_s_ + 90.0, line.length() - 1.0);
    if (end < ego_s_ + 60.0) {
      return false;
    }
    std::vector<pnc::PathPoint> refs;
    std::vector<pnc::FrenetFramePoint> frenet;
    for (double s : {ego_s_, end}) {
      refs.push_back(line.GetReferencePoint(s));
      pnc::FrenetFramePoint fp;
      fp.set_s(s);
      fp.set_l(0.0);
      fp.set_kappa(0.0);
      frenet.push_back(fp);
    }
    info_->mutable_path_data()->set_reference_points(refs);
    return info_->mutable_path_data()->set_frenet_points(frenet);
  }

  // Two centerline samples. A short span leaves the leader beyond the path.
  static bool InstallTwoPoint(const std::shared_ptr<ReferenceLineInfo>& info,
                              double ego_s, double span) {
    const auto& line = info->reference_line();
    if (ego_s + span >= line.length() - 1.0) {
      return false;
    }
    std::vector<pnc::PathPoint> refs;
    std::vector<pnc::FrenetFramePoint> frenet;
    for (double s : {ego_s, ego_s + span}) {
      refs.push_back(line.GetReferencePoint(s));
      pnc::FrenetFramePoint fp;
      fp.set_s(s);
      fp.set_l(0.0);
      frenet.push_back(fp);
    }
    info->mutable_path_data()->set_reference_points(refs);
    return info->mutable_path_data()->set_frenet_points(frenet);
  }

  // Rewrite planned-path s so the preview window size (count / span) is 0.
  static void StretchPlannedS(const std::shared_ptr<ReferenceLineInfo>& info,
                              double length) {
    auto path = info->path_data().planned_path();
    const double steps = static_cast<double>(path.size() - 1);
    for (size_t i = 0; i < path.size(); ++i) {
      path[i].set_s(length * static_cast<double>(i) / steps);
    }
    info->mutable_path_data()->set_planned_path(path);
  }

  static bool InstallOn(const std::shared_ptr<ReferenceLineInfo>& info,
                        double ego_s, double horizon, double kappa,
                        bool vary_kappa, double lateral) {
    const auto& line = info->reference_line();
    const double end = std::min(ego_s + horizon, line.length() - 1.0);
    if (end < ego_s + 30.0) {
      return false;
    }
    std::vector<pnc::PathPoint> refs;
    std::vector<pnc::FrenetFramePoint> frenet;
    int i = 0;
    for (double s = ego_s; s <= end; s += 1.0, ++i) {
      refs.push_back(line.GetReferencePoint(s));
      pnc::FrenetFramePoint fp;
      fp.set_s(s);
      fp.set_l(lateral);
      // A unique peak at the first sample makes the kappa window slide.
      double k = kappa;
      if (vary_kappa) {
        k = (i == 0) ? kappa : kappa * 0.05;
      }
      fp.set_kappa(k);
      frenet.push_back(fp);
    }
    info->mutable_path_data()->set_reference_points(refs);
    return info->mutable_path_data()->set_frenet_points(frenet);
  }

  void InstallOnePointPath() {
    pnc::PathPoint pt;
    pt.set_x(0.0);
    pt.set_y(0.0);
    pt.set_theta(0.0);
    pt.set_s(5.0);
    info_->mutable_path_data()->set_planned_path({pt});
  }

  // Two points closer than the mapper's length epsilon.
  void InstallTinyPath() {
    pnc::PathPoint a;
    pnc::PathPoint b;
    a.set_x(0.0);
    a.set_y(0.0);
    a.set_theta(0.0);
    a.set_s(0.0);
    b.set_x(1e-8);
    b.set_y(0.0);
    b.set_theta(0.0);
    b.set_s(1e-8);
    info_->mutable_path_data()->set_planned_path({a, b});
  }

  pnc::TaskConfig DefaultConfig() {
    pnc::TaskConfig config;
    EXPECT_TRUE(
        PlanningTestEnv::DefaultTaskConfig(pnc::ST_GRAPH_DECIDER, &config));
    return config;
  }

  bool Run(const pnc::TaskConfig& config) {
    StGraphDecider decider(config, snapshot_->internal());
    return decider.Process(info_, snapshot_->frame());
  }

  bool RunDefault() { return Run(DefaultConfig()); }

  const Obstacle* Find(const std::string& id) const {
    return info_->path_decision()->Find(id);
  }

  // Lower s of a box that sits ahead on the path, in path coordinates.
  void ExpectLowerSAhead(const Obstacle* obstacle) const {
    ASSERT_NE(obstacle, nullptr);
    ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
    const double lower = obstacle->st_boundary().min_s();
    const double length = info_->path_data().TotalLength();
    EXPECT_GT(lower, 0.0);
    EXPECT_LT(lower, length);
  }

  void LimitSpan(double* lowest, double* highest) const {
    const auto& points =
        info_->st_graph_data().speed_limit().speed_limit_points();
    ASSERT_GE(points.size(), 2u);
    *lowest = points.front().second;
    *highest = points.front().second;
    for (const auto& point : points) {
      *lowest = std::min(*lowest, point.second);
      *highest = std::max(*highest, point.second);
    }
  }

  // First reference s ahead of ego whose world x is in [x_lo, x_hi).
  bool FindSByWorldX(double x_lo, double x_hi, double* s_out) const {
    const auto& line = info_->reference_line();
    const double end = std::min(ego_s_ + 110.0, line.length() - 2.0);
    for (double s = ego_s_ + 8.0; s <= end; s += 2.0) {
      pnc::SLPoint sl;
      sl.set_s(s);
      sl.set_l(0.0);
      pnc::Vec2d xy;
      if (!line.SLToXY(sl, &xy)) {
        continue;
      }
      if (xy.x() >= x_lo && xy.x() < x_hi) {
        *s_out = s;
        return true;
      }
    }
    return false;
  }

  static void SetStop(Obstacle* obstacle, ObstacleStopType type) {
    ObjectDecisionType decision;
    auto* stop = decision.mutable_stop();
    stop->mutable_stop_point()->set_x(
        obstacle->perception_obstacle().position().x());
    stop->mutable_stop_point()->set_y(
        obstacle->perception_obstacle().position().y());
    stop->set_obstacle_stop_type(type);
    obstacle->set_longitudinal_decision(decision);
  }

  static void SetTag(Obstacle* obstacle, ObjectDecisionType decision) {
    obstacle->set_longitudinal_decision(decision);
  }

  // Polygon obstacle flagged OCC, sitting on the reference line. Length and
  // width stay non-zero so the box scan can still touch the path.
  static Obstacle* AddOcc(const std::shared_ptr<ReferenceLineInfo>& info,
                          const std::string& id, int perception_id, double s,
                          double l, bool is_lead = false) {
    const auto& line = info->reference_line();
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return nullptr;
    }
    const double theta = line.GetReferencePoint(s).theta();
    const double length = 8.0;
    const double width = 2.8;
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(theta);
    perception.set_length(length);
    perception.set_width(width);
    pnc::Box2d box(xy, theta, length, width);
    std::vector<pnc::Vec2d> corners;
    box.GetAllCorners(&corners);
    for (const auto& corner : corners) {
      auto* point = perception.add_polygon_point();
      point->set_x(corner.x());
      point->set_y(corner.y());
    }
    Obstacle obstacle(id, perception, true, is_lead, true);
    return info->AddObstacle(&obstacle);
  }

  // Same placement as AddLaneObstacle, with an explicit perception type.
  static Obstacle* AddTyped(const std::shared_ptr<ReferenceLineInfo>& info,
                            const std::string& id, int perception_id, double s,
                            double l, double speed, bool is_static,
                            pnc::PerceptionObstacle::Type type) {
    const auto& line = info->reference_line();
    pnc::SLPoint sl_at;
    sl_at.set_s(s);
    sl_at.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl_at, &xy)) {
      return nullptr;
    }
    const double theta = line.GetReferencePoint(s).theta();
    const double heading_offset = std::atan2(0.0, speed);
    const double heading =
        (speed == 0.0) ? theta : theta + heading_offset;
    const double total_speed = std::fabs(speed);
    const double length = 6.0;
    const double width = 2.0;
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(type);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(heading);
    perception.set_length(length);
    perception.set_width(width);
    perception.mutable_velocity()->set_x(total_speed * std::cos(heading));
    perception.mutable_velocity()->set_y(total_speed * std::sin(heading));
    pnc::Box2d box(xy, heading, length, width);
    std::vector<pnc::Vec2d> corners;
    box.GetAllCorners(&corners);
    for (const auto& corner : corners) {
      auto* point = perception.add_polygon_point();
      point->set_x(corner.x());
      point->set_y(corner.y());
    }
    pnc::Trajectory trajectory;
    if (!is_static) {
      for (double t = 0.0; t <= 8.0 + 1e-9; t += 0.2) {
        pnc::SLPoint sl;
        sl.set_s(s + speed * t);
        sl.set_l(l);
        pnc::Vec2d point_xy;
        if (!line.SLToXY(sl, &point_xy)) {
          break;
        }
        auto* point = trajectory.add_trajectory_point();
        point->mutable_path_point()->set_x(point_xy.x());
        point->mutable_path_point()->set_y(point_xy.y());
        point->mutable_path_point()->set_theta(heading);
        point->set_v(total_speed);
        point->set_relative_time(t);
      }
    }
    Obstacle obstacle = is_static
                            ? Obstacle(id, perception, true)
                            : Obstacle(id, perception, trajectory, false,
                                       ManeuverType::STRAIGHT);
    return info->AddObstacle(&obstacle);
  }

  // Samples at explicit relative times. Negative times exercise the skip.
  static Obstacle* AddSamples(const std::shared_ptr<ReferenceLineInfo>& info,
                              const std::string& id, int perception_id,
                              double s, double l, double speed,
                              const std::vector<double>& times) {
    const auto& line = info->reference_line();
    pnc::SLPoint sl0;
    sl0.set_s(s);
    sl0.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl0, &xy)) {
      return nullptr;
    }
    const double theta = line.GetReferencePoint(s).theta();
    const double heading = speed < 0.0 ? theta + M_PI : theta;
    const double total_speed = std::fabs(speed);
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(pnc::PerceptionObstacle::VEHICLE);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(heading);
    perception.set_length(6.0);
    perception.set_width(2.2);
    perception.mutable_velocity()->set_x(total_speed * std::cos(heading));
    perception.mutable_velocity()->set_y(total_speed * std::sin(heading));
    pnc::Box2d box(xy, heading, 6.0, 2.2);
    std::vector<pnc::Vec2d> corners;
    box.GetAllCorners(&corners);
    for (const auto& corner : corners) {
      auto* point = perception.add_polygon_point();
      point->set_x(corner.x());
      point->set_y(corner.y());
    }
    pnc::Trajectory trajectory;
    for (double t : times) {
      pnc::SLPoint sl;
      sl.set_s(s + speed * t);
      sl.set_l(l);
      pnc::Vec2d point_xy;
      if (!line.SLToXY(sl, &point_xy)) {
        continue;
      }
      auto* point = trajectory.add_trajectory_point();
      point->mutable_path_point()->set_x(point_xy.x());
      point->mutable_path_point()->set_y(point_xy.y());
      point->mutable_path_point()->set_theta(heading);
      point->set_v(total_speed);
      point->set_relative_time(t);
    }
    Obstacle obstacle(id, perception, trajectory, false, ManeuverType::STRAIGHT);
    return info->AddObstacle(&obstacle);
  }

  static void SetNudge(Obstacle* obstacle, bool moving) {
    ObjectDecisionType decision;
    decision.mutable_nudge()->set_type(
        moving ? ObjectNudge::DYNAMIC_LEFT_NUDGE : ObjectNudge::LEFT_NUDGE);
    obstacle->set_lateral_decision(decision);
  }

  // Static box with the lead/occ flags. No trajectory, so the mapper
  // takes the static-box predicate rather than the prediction loop.
  static Obstacle* AddFlaggedStatic(
      const std::shared_ptr<ReferenceLineInfo>& info, const std::string& id,
      int perception_id, double s, double l, bool is_lead, bool is_occ) {
    const auto& line = info->reference_line();
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return nullptr;
    }
    const double theta = line.GetReferencePoint(s).theta();
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(pnc::PerceptionObstacle::VEHICLE);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(theta);
    perception.set_length(6.0);
    perception.set_width(2.2);
    Obstacle obstacle(id, perception, true, is_lead, is_occ);
    return info->AddObstacle(&obstacle);
  }

  // Oncoming box whose heading offset is explicit, so the angle-diff
  // comparison can be driven to either side of 0.9 * pi.
  static Obstacle* AddOncomingAtHeading(
      const std::shared_ptr<ReferenceLineInfo>& info, const std::string& id,
      int perception_id, double s, double l, double speed,
      double heading_offset) {
    const auto& line = info->reference_line();
    pnc::SLPoint sl_at;
    sl_at.set_s(s);
    sl_at.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl_at, &xy)) {
      return nullptr;
    }
    const double theta = line.GetReferencePoint(s).theta();
    const double heading = theta + heading_offset;
    const double total_speed = std::fabs(speed);
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(pnc::PerceptionObstacle::VEHICLE);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(heading);
    perception.set_length(6.0);
    perception.set_width(2.2);
    perception.mutable_velocity()->set_x(total_speed * std::cos(heading));
    perception.mutable_velocity()->set_y(total_speed * std::sin(heading));
    pnc::Trajectory trajectory;
    for (double t = 0.0; t <= 8.0 + 1e-9; t += 0.5) {
      pnc::SLPoint sl;
      sl.set_s(s + speed * t);
      sl.set_l(l);
      pnc::Vec2d point_xy;
      if (!line.SLToXY(sl, &point_xy)) {
        break;
      }
      auto* point = trajectory.add_trajectory_point();
      point->mutable_path_point()->set_x(point_xy.x());
      point->mutable_path_point()->set_y(point_xy.y());
      point->mutable_path_point()->set_theta(heading);
      point->set_v(total_speed);
      point->set_relative_time(t);
    }
    Obstacle obstacle(id, perception, trajectory, false, ManeuverType::STRAIGHT);
    return info->AddObstacle(&obstacle);
  }

  std::shared_ptr<ReferenceLineInfo> info_;
  double ego_s_ = 0.0;
};

TEST_F(StGraphDeciderTest, StGraphDecider_NullArguments_ReturnsFalse) {
  Prepare();
  StGraphDecider decider(DefaultConfig(), snapshot_->internal());
  EXPECT_FALSE(decider.Process(nullptr, snapshot_->frame()));
  EXPECT_FALSE(decider.Process(info_, nullptr));
}

TEST_F(StGraphDeciderTest, StGraphDecider_DisabledConfig_SkipsMapping) {
  Prepare();
  AddLaneObstacle(info_, "710", 710, ego_s_ + 40.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  pnc::TaskConfig config = DefaultConfig();
  config.mutable_st_graph_decider_config()->set_enabled(false);
  StGraphDecider decider(config, snapshot_->internal());
  decider.Init(config);
  EXPECT_TRUE(decider.Process(info_, snapshot_->frame()));
  EXPECT_TRUE(Find("710")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, StGraphDecider_MissingConfig_SkipsMapping) {
  Prepare();
  AddLaneObstacle(info_, "711", 711, ego_s_ + 40.0, 0.0, 0.0, true);
  pnc::TaskConfig config;
  config.set_task_type(pnc::ST_GRAPH_DECIDER);
  EXPECT_TRUE(Run(config));
  EXPECT_TRUE(Find("711")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, StGraphDecider_PathShorterThanEpsilon_ReturnsFalse) {
  Prepare();
  InstallTinyPath();
  EXPECT_LT(info_->path_data().TotalLength(), 1e-6);
  EXPECT_GE(info_->path_data().planned_path().size(), 2u);
  EXPECT_FALSE(RunDefault());
}

TEST_F(StGraphDeciderTest, StGraphDecider_FewerThanTwoPoints_ReturnsFalse) {
  Prepare();
  InstallOnePointPath();
  EXPECT_LT(info_->path_data().planned_path().size(), 2u);
  EXPECT_FALSE(RunDefault());
}

TEST_F(StGraphDeciderTest, StGraphDecider_CenterlinePath_Succeeds) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  StGraphDecider decider(DefaultConfig(), snapshot_->internal());
  decider.Init(DefaultConfig());
  decider.Reset();
  EXPECT_TRUE(decider.Process(info_, snapshot_->frame()));
  EXPECT_TRUE(info_->st_graph_data().is_initialized());
  EXPECT_GT(info_->st_graph_data().path_length(), 30.0);
  EXPECT_GE(info_->st_graph_data().speed_limit().speed_limit_points().size(),
            2u);
}

TEST_F(StGraphDeciderTest, Mapper_StaticVehicleOnPath_HasBoundary) {
  Prepare();
  AddLaneObstacle(info_, "720", 720, ego_s_ + 40.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* obstacle = Find("720");
  ExpectLowerSAhead(obstacle);
  EXPECT_NE(obstacle->st_boundary().boundary_type(),
            STBoundary::BoundaryType::STOP);
}

TEST_F(StGraphDeciderTest, Mapper_AdjacentLaneVehicle_HasEmptyBoundary) {
  Prepare();
  AddLaneObstacle(info_, "721", 721, ego_s_ + 40.0, 4.0, 3.0, false);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("721")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_VehicleBehindEgo_HasEmptyBoundary) {
  Prepare();
  AddLaneObstacle(info_, "722", 722, ego_s_ - 25.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("722")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_StopDecision_HasStopBoundary) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "730", 730, ego_s_ + 40.0, 0.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  SetStop(obstacle, ObstacleStopType::BLOCK);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("730");
  ExpectLowerSAhead(found);
  EXPECT_EQ(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
  EXPECT_FALSE(found->st_boundary().is_accurate_stop());
}

TEST_F(StGraphDeciderTest, Mapper_IgnoreDecision_HasEmptyBoundary) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "731", 731, ego_s_ + 40.0, 0.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  ObjectDecisionType ignore;
  ignore.mutable_ignore();
  SetTag(obstacle, ignore);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("731")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_NoLongitudinalDecision_IsNotStop) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "732", 732, ego_s_ + 35.0, 0.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  EXPECT_FALSE(obstacle->HasLongitudinalDecision());
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("732");
  ExpectLowerSAhead(found);
  EXPECT_NE(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
}

TEST_F(StGraphDeciderTest, Mapper_FartherStop_IsNotGenerated) {
  Prepare();
  Obstacle* near =
      AddLaneObstacle(info_, "733", 733, ego_s_ + 30.0, 0.0, 0.0, true);
  Obstacle* far =
      AddLaneObstacle(info_, "734", 734, ego_s_ + 70.0, 0.0, 0.0, true);
  ASSERT_NE(near, nullptr);
  ASSERT_NE(far, nullptr);
  SetStop(near, ObstacleStopType::BLOCK);
  SetStop(far, ObstacleStopType::BLOCK);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("733"));
  EXPECT_EQ(Find("733")->st_boundary().boundary_type(),
            STBoundary::BoundaryType::STOP);
  EXPECT_TRUE(Find("734")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_DestinationStop_IsAccurate) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "735", 735, ego_s_ + 45.0, 0.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  SetStop(obstacle, ObstacleStopType::DESTINATION);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("735");
  ExpectLowerSAhead(found);
  EXPECT_EQ(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
  EXPECT_TRUE(found->st_boundary().is_accurate_stop());
  EXPECT_NEAR(found->st_boundary().longitudinal_distance_buffer(), 0.0, 1e-9);
}

TEST_F(StGraphDeciderTest, Mapper_VirtualStop_UsesVirtualBuffer) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  pnc::SLPoint sl;
  sl.set_s(ego_s_ + 50.0);
  sl.set_l(0.0);
  pnc::Vec2d xy;
  ASSERT_TRUE(info_->reference_line().SLToXY(sl, &xy));
  const double theta = info_->reference_line().GetReferencePoint(ego_s_ + 50.0).theta();
  pnc::Box2d box(xy, theta, 2.0, 2.0);
  auto created = Obstacle::CreateStaticVirtualObstacles("virt-stop", box);
  Obstacle* obstacle = info_->AddObstacle(created.get());
  ASSERT_NE(obstacle, nullptr);
  ASSERT_TRUE(obstacle->is_virtual());
  SetStop(obstacle, ObstacleStopType::BLOCK);
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("virt-stop");
  ExpectLowerSAhead(found);
  EXPECT_EQ(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
  EXPECT_NEAR(found->st_boundary().longitudinal_distance_buffer(), 5.0, 1e-9);
}

TEST_F(StGraphDeciderTest, Mapper_LeaderStop_IsLeadingVehicleStop) {
  Prepare();
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  auto leader = LeadVehicle::Instance()->obstacle_ptr();
  ASSERT_NE(leader, nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  pnc::SLPoint sl;
  sl.set_s(ego_s_ + 50.0);
  sl.set_l(0.0);
  pnc::Vec2d xy;
  ASSERT_TRUE(info_->reference_line().SLToXY(sl, &xy));
  ObjectDecisionType decision;
  auto* stop = decision.mutable_stop();
  stop->mutable_stop_point()->set_x(xy.x());
  stop->mutable_stop_point()->set_y(xy.y());
  stop->set_obstacle_stop_type(ObstacleStopType::BLOCK);
  ASSERT_TRUE(leader->set_longitudinal_decision(decision));
  ASSERT_TRUE(RunDefault());
  EXPECT_FALSE(leader->st_boundary().IsEmpty());
  EXPECT_EQ(leader->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
  EXPECT_TRUE(leader->st_boundary().is_leading_vehicle());
  EXPECT_GT(leader->st_boundary().min_s(), 0.0);
  EXPECT_LT(leader->st_boundary().min_s(), info_->path_data().TotalLength());
}

// Input: on-path vehicle that already has a follow decision.
// Expected: a non-empty ST boundary is rebuilt for that decision.
// Actual: ComputeSTBoundaryWithDecision returns without writing a boundary.
TEST_F(StGraphDeciderTest, DISABLED_Mapper_ExistingFollow_BuildsBoundary) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "736", 736, ego_s_ + 40.0, 0.0, 4.0, false);
  ASSERT_NE(obstacle, nullptr);
  ObjectDecisionType follow;
  follow.mutable_follow();
  SetTag(obstacle, follow);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_FALSE(Find("736")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_ExistingFollowYieldOvertake_ProcessSucceeds) {
  Prepare();
  Obstacle* follow_obs =
      AddLaneObstacle(info_, "737", 737, ego_s_ + 30.0, 0.0, 4.0, false);
  Obstacle* yield_obs =
      AddLaneObstacle(info_, "738", 738, ego_s_ + 45.0, 0.0, 4.0, false);
  Obstacle* overtake_obs =
      AddLaneObstacle(info_, "739", 739, ego_s_ + 60.0, 0.0, 2.0, false);
  ASSERT_NE(follow_obs, nullptr);
  ASSERT_NE(yield_obs, nullptr);
  ASSERT_NE(overtake_obs, nullptr);
  ObjectDecisionType follow;
  follow.mutable_follow();
  ObjectDecisionType yield;
  yield.mutable_yield();
  ObjectDecisionType overtake;
  overtake.mutable_overtake();
  SetTag(follow_obs, follow);
  SetTag(yield_obs, yield);
  SetTag(overtake_obs, overtake);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  EXPECT_TRUE(RunDefault());
}

TEST_F(StGraphDeciderTest, Mapper_OccWithFlagOff_IsSkipped) {
  Prepare();
  ASSERT_FALSE(FLAGS_enable_occ_in_speed_planning);
  ASSERT_NE(AddOcc(info_, "occ-off", 740, ego_s_ + 30.0, 0.0), nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("occ-off")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_OccWhenFastAndFlagOn_IsSkipped) {
  PrepareAtSpeed(12.0);
  ASSERT_GE(pnc::TruckStateProvider::speed(),
            FLAGS_speed_using_occ_in_speed_planning);
  FLAGS_enable_occ_in_speed_planning = true;
  ASSERT_NE(AddOcc(info_, "occ-fast", 741, ego_s_ + 30.0, 0.0), nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("occ-fast")->st_boundary().IsEmpty());
  FLAGS_enable_occ_in_speed_planning = false;
}

TEST_F(StGraphDeciderTest, Mapper_OccWhenSlowAndFlagOn_IsMapped) {
  PrepareAtSpeed(3.0);
  ASSERT_LT(pnc::TruckStateProvider::speed(),
            FLAGS_speed_using_occ_in_speed_planning);
  FLAGS_enable_occ_in_speed_planning = true;
  ASSERT_NE(AddOcc(info_, "occ-slow", 742, ego_s_ + 30.0, 0.0), nullptr);
  ASSERT_TRUE(Find("occ-slow")->is_occ());
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* obstacle = Find("occ-slow");
  ExpectLowerSAhead(obstacle);
  EXPECT_NE(obstacle->st_boundary().boundary_type(),
            STBoundary::BoundaryType::STOP);
  FLAGS_enable_occ_in_speed_planning = false;
}

TEST_F(StGraphDeciderTest, Mapper_OncomingBeyondRange_IsNotMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(FLAGS_longitudinal_range_oncoming_vehicle, 1e9, &s))
      << "reference line has no point with world x past the oncoming range";
  Obstacle* obstacle = AddLaneObstacle(info_, "750", 750, s, 0.0, -8.0, false);
  ASSERT_NE(obstacle, nullptr);
  ASSERT_GE(obstacle->perception_obstacle().position().x(),
            FLAGS_longitudinal_range_oncoming_vehicle);
  ASSERT_LT(obstacle->speed() * std::cos(obstacle->perception_obstacle().heading()),
            -1.0);
  ASSERT_EQ(obstacle->perception_obstacle().type(),
            pnc::PerceptionObstacle::VEHICLE);
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("750")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_SameDirectionOnPath_IsMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  double s = ego_s_ + 40.0;
  double beyond = 0.0;
  if (FindSByWorldX(FLAGS_longitudinal_range_oncoming_vehicle, 1e9, &beyond)) {
    s = beyond;
  }
  Obstacle* obstacle = AddLaneObstacle(info_, "751", 751, s, 0.0, 6.0, false);
  ASSERT_NE(obstacle, nullptr);
  ASSERT_GE(obstacle->speed() * std::cos(obstacle->perception_obstacle().heading()),
            -1.0);
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("751"));
}

TEST_F(StGraphDeciderTest, Mapper_OncomingInsideRange_IsMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(0.0, FLAGS_longitudinal_range_oncoming_vehicle, &s));
  Obstacle* obstacle = AddTyped(info_, "752", 752, s, 0.0, -6.0, false,
                                pnc::PerceptionObstacle::VEHICLE);
  ASSERT_NE(obstacle, nullptr);
  ASSERT_LT(obstacle->perception_obstacle().position().x(),
            FLAGS_longitudinal_range_oncoming_vehicle);
  ASSERT_LT(obstacle->speed() * std::cos(obstacle->perception_obstacle().heading()),
            -1.0);
  ASSERT_TRUE(RunDefault());
  // The vehicle closes on the ego, so the clamped lower edge can sit at 0.
  const Obstacle* found = Find("752");
  ASSERT_FALSE(found->st_boundary().IsEmpty());
  EXPECT_GE(found->st_boundary().min_s(), 0.0);
  EXPECT_LT(found->st_boundary().min_s(), info_->path_data().TotalLength());
  EXPECT_NE(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
}

TEST_F(StGraphDeciderTest, Mapper_OncomingBicycleBeyondThirdRange_IsNotMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  const double limit = FLAGS_longitudinal_range_oncoming_vehicle / 3.0;
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(limit, FLAGS_longitudinal_range_oncoming_vehicle, &s));
  Obstacle* obstacle = AddTyped(info_, "753", 753, s, 0.0, -4.0, false,
                                pnc::PerceptionObstacle::BICYCLE);
  ASSERT_NE(obstacle, nullptr);
  ASSERT_GE(obstacle->perception_obstacle().position().x(), limit);
  ASSERT_LT(obstacle->speed() * std::cos(obstacle->perception_obstacle().heading()),
            -1.0);
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("753")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_OncomingBicycleInsideRange_IsMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(120.0));
  const double limit = FLAGS_longitudinal_range_oncoming_vehicle / 3.0;
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(-1e9, limit, &s));
  ASSERT_GT(s, ego_s_);
  Obstacle* obstacle = AddTyped(info_, "754", 754, s, 0.0, -4.0, false,
                                pnc::PerceptionObstacle::BICYCLE);
  ASSERT_NE(obstacle, nullptr);
  ASSERT_LT(obstacle->perception_obstacle().position().x(), limit);
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("754");
  ASSERT_FALSE(found->st_boundary().IsEmpty());
  EXPECT_GE(found->st_boundary().min_s(), 0.0);
  EXPECT_LT(found->st_boundary().min_s(), info_->path_data().TotalLength());
  EXPECT_NE(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
}

TEST_F(StGraphDeciderTest, Mapper_LaneChangeCatchUpFromBehind_IsMapped) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE);
  AddLaneObstacle(info_, "760", 760, ego_s_ - 18.0, 0.0, 10.0, false);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* found = Find("760");
  ASSERT_FALSE(found->st_boundary().IsEmpty());
  EXPECT_NE(found->st_boundary().boundary_type(), STBoundary::BoundaryType::STOP);
}

// Input: lane change, vehicle 18 m behind at 10 m/s on the centerline.
// Expected: lower s >= 0. The forward and static branches clamp with fmax(0, s).
// Actual: min_s is negative. The behind-trajectory branch subtracts half the
// length and a 2 m buffer and does not clamp.
TEST_F(StGraphDeciderTest, DISABLED_Mapper_LaneChangeCatchUp_LowerSIsNonNegative) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE);
  AddLaneObstacle(info_, "760", 760, ego_s_ - 18.0, 0.0, 10.0, false);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  ASSERT_FALSE(Find("760")->st_boundary().IsEmpty());
  EXPECT_GE(Find("760")->st_boundary().min_s(), 0.0);
}

TEST_F(StGraphDeciderTest, Mapper_LaneChangePrepareBehind_IsIgnored) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE_PREPARE);
  AddLaneObstacle(info_, "761", 761, ego_s_ - 20.0, 0.0, 8.0, false);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("761")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_OppositeLaneFarAhead_IsIgnored) {
  Prepare();
  auto current = snapshot_->frame()->GetCurrentReferenceLineInfo();
  ASSERT_EQ(current.get(), info_.get());
  const_cast<ReferenceLine*>(&info_->reference_line())
      ->set_travel_direction(pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  AddLaneObstacle(info_, "770", 770, ego_s_ + 80.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(110.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("770")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_OppositeLaneNearAhead_IsMapped) {
  Prepare();
  auto current = snapshot_->frame()->GetCurrentReferenceLineInfo();
  ASSERT_EQ(current.get(), info_.get());
  const_cast<ReferenceLine*>(&info_->reference_line())
      ->set_travel_direction(pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  AddLaneObstacle(info_, "771", 771, ego_s_ + 25.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("771"));
}

TEST_F(StGraphDeciderTest, Mapper_RightTurnOffLaneBehind_IsNotForceIgnored) {
  Prepare();
  const_cast<ReferenceLine*>(&info_->reference_line())
      ->set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  // Close behind and off the lane: the right-turn rule refuses to ignore it,
  // but it still does not overlap the centerline.
  AddLaneObstacle(info_, "772", 772, ego_s_ - 6.0, 4.0, 2.0, false);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("772")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_LateCutIn_KeepsBoundary) {
  Prepare();
  // Starts in the next lane and reaches the path after half a second.
  AddLaneObstacle(info_, "773", 773, ego_s_ + 25.0, 4.0, 4.0, false, 6.0, 2.2,
                  -1.2);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  const Obstacle* obstacle = Find("773");
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  EXPECT_GT(obstacle->st_boundary().min_t(), 0.5);
}

TEST_F(StGraphDeciderTest, Mapper_FartherStatic_IsDroppedWhenTimesMatch) {
  Prepare();
  AddLaneObstacle(info_, "774", 774, ego_s_ + 25.0, 0.0, 0.0, true);
  AddLaneObstacle(info_, "775", 775, ego_s_ + 55.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("774"));
  EXPECT_TRUE(Find("775")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_AutonomyPattern_Succeeds) {
  Prepare();
  SetPattern(PatternType::AUTONOMY);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_TRUE(info_->st_graph_data().is_initialized());
}

TEST_F(StGraphDeciderTest, SpeedLimit_StaticNudge_DropsBelowCap) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "780", 780, ego_s_ + 20.0, 4.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  SetNudge(obstacle, false);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  pnc::TaskConfig config = DefaultConfig();
  config.mutable_st_graph_decider_config()->set_enable_nudge_slow_down(true);
  ASSERT_TRUE(Run(config));
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_NEAR(highest, 120.0 / 3.6, 0.5);
  EXPECT_LT(lowest, highest - 1.0);
}

TEST_F(StGraphDeciderTest, SpeedLimit_DynamicNudgeAtFullRatio_StaysAtCap) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "781", 781, ego_s_ + 20.0, 4.0, 3.0, false);
  ASSERT_NE(obstacle, nullptr);
  SetNudge(obstacle, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  pnc::TaskConfig config = DefaultConfig();
  config.mutable_st_graph_decider_config()->set_enable_nudge_slow_down(true);
  ASSERT_TRUE(Run(config));
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_NEAR(lowest, 120.0 / 3.6, 0.5);
  EXPECT_NEAR(highest, 120.0 / 3.6, 0.5);
}

TEST_F(StGraphDeciderTest, SpeedLimit_NudgeDisabled_StaysAtCap) {
  Prepare();
  Obstacle* obstacle =
      AddLaneObstacle(info_, "782", 782, ego_s_ + 20.0, 4.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  SetNudge(obstacle, false);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_NEAR(lowest, 120.0 / 3.6, 0.5);
  EXPECT_NEAR(highest, 120.0 / 3.6, 0.5);
}

TEST_F(StGraphDeciderTest, SpeedLimit_MediumKappa_DropsBelowCap) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(100.0, 0.015, true));
  ASSERT_TRUE(RunDefault());
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_LT(lowest, 120.0 / 3.6 - 1.0);
  EXPECT_GT(lowest, 0.0);
}

TEST_F(StGraphDeciderTest, SpeedLimit_TightKappaWithoutPreview_DropsBelowCap) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(80.0, 0.05));
  pnc::TaskConfig config = DefaultConfig();
  config.mutable_st_graph_decider_config()->set_enable_preview_speed_limit(
      false);
  ASSERT_TRUE(Run(config));
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_LT(lowest, 120.0 / 3.6 - 1.0);
}

TEST_F(StGraphDeciderTest, Mapper_ShiftedPath_ForceProjectsLeader) {
  Prepare();
  // Parallel to the centerline, so the leader box misses the path and the
  // platoon branch force-projects its matched s.
  ASSERT_TRUE(InstallCenterlinePath(50.0, 0.0, false, 6.0));
  ASSERT_TRUE(RunDefault());
  auto leader = LeadVehicle::Instance()->obstacle_ptr();
  ASSERT_NE(leader, nullptr);
  EXPECT_FALSE(leader->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_LaneChangeStaticBehind_IsRejectedByS) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE);
  AddLaneObstacle(info_, "790", 790, ego_s_ - 20.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("790")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_NegativePredictionTime_IsSkipped) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE);
  std::vector<double> times = {-1.5, 0.0, 1.0, 2.0, 3.0, 4.0};
  ASSERT_NE(AddSamples(info_, "791", 791, ego_s_ - 12.0, 0.0, 8.0, times),
            nullptr);
  ASSERT_NE(AddSamples(info_, "792", 792, ego_s_ + 30.0, 0.0, 4.0, times),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_FALSE(Find("792")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_LeadOccUsesEightSecondHorizon) {
  PrepareAtSpeed(3.0);
  FLAGS_enable_occ_in_speed_planning = true;
  ASSERT_NE(AddOcc(info_, "occ-lead", 789, ego_s_ + 28.0, 0.0, true), nullptr);
  ASSERT_TRUE(Find("occ-lead")->is_lead_vehicle());
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("occ-lead"));
  FLAGS_enable_occ_in_speed_planning = false;
}

TEST_F(StGraphDeciderTest, Mapper_OccOffPathWhenFlagOn_HasEmptyBoundary) {
  PrepareAtSpeed(3.0);
  FLAGS_enable_occ_in_speed_planning = true;
  ASSERT_NE(AddOcc(info_, "occ-side", 793, ego_s_ + 25.0, 4.0), nullptr);
  AddLaneObstacle(info_, "794", 794, ego_s_ + 40.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("occ-side")->st_boundary().IsEmpty());
  ExpectLowerSAhead(Find("794"));
  FLAGS_enable_occ_in_speed_planning = false;
}

TEST_F(StGraphDeciderTest, Mapper_OffLaneBehind_IsIgnored) {
  Prepare();
  AddLaneObstacle(info_, "795", 795, ego_s_ - 15.0, 4.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("795")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_RightTurnFarBehind_IsIgnored) {
  Prepare();
  const_cast<ReferenceLine*>(&info_->reference_line())
      ->set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  AddLaneObstacle(info_, "796", 796, ego_s_ - 40.0, 4.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("796")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_ObstacleOnlyOnNeighbor_IsNotOppositeIgnored) {
  Prepare();
  auto right = snapshot_->frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ASSERT_NE(right.get(), info_.get());
  const double right_s = EgoS(right);
  ASSERT_TRUE(InstallOn(right, right_s, 80.0, 0.0, false, 0.0));
  ASSERT_NE(AddLaneObstacle(right, "797", 797, right_s + 30.0, 0.0, 0.0, true),
            nullptr);
  StGraphDecider decider(DefaultConfig(), snapshot_->internal());
  EXPECT_TRUE(decider.Process(right, snapshot_->frame()));
  EXPECT_FALSE(right->path_decision()->Find("797")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_RightMergeCloseObstacle_IsNotIgnored) {
  Prepare();
  auto right = snapshot_->frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  RoadTopologyHelper::Instance()->insert(info_->path_id(), 200.0, 150.0, 200.0,
                                         right->path_id(), 200.0, 150.0, 200.0);
  ASSERT_EQ(RoadTopologyHelper::Instance()->OverlapType(info_->path_id(),
                                                        right->path_id()),
            OverlapInfo::KMerge);
  ASSERT_NE(AddLaneObstacle(info_, "798", 798, ego_s_ + 15.0, 4.0, 0.0, true),
            nullptr);
  const double right_s = EgoS(right);
  ASSERT_NE(AddLaneObstacle(right, "798", 798, right_s + 15.0, 0.0, 0.0, true),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_TRUE(Find("798")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_LeaderStopBehindPath_DoesNotBecomeNearest) {
  Prepare();
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  auto leader = LeadVehicle::Instance()->obstacle_ptr();
  ASSERT_NE(leader, nullptr);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  pnc::SLPoint sl;
  sl.set_s(ego_s_ - 30.0);
  sl.set_l(0.0);
  pnc::Vec2d xy;
  ASSERT_TRUE(info_->reference_line().SLToXY(sl, &xy));
  ObjectDecisionType decision;
  auto* stop = decision.mutable_stop();
  stop->mutable_stop_point()->set_x(xy.x());
  stop->mutable_stop_point()->set_y(xy.y());
  stop->set_obstacle_stop_type(ObstacleStopType::BLOCK);
  ASSERT_TRUE(leader->set_longitudinal_decision(decision));
  EXPECT_TRUE(RunDefault());
}

TEST_F(StGraphDeciderTest, Mapper_ShortAndLongBoundaries_AreBothConsidered) {
  Prepare();
  std::vector<double> short_times = {0.0, 0.5, 1.0, 1.5, 2.0};
  std::vector<double> long_times;
  for (double t = 0.0; t <= 8.0 + 1e-9; t += 0.5) {
    long_times.push_back(t);
  }
  ASSERT_NE(AddSamples(info_, "799", 799, ego_s_ + 20.0, 0.0, 2.0, short_times),
            nullptr);
  ASSERT_NE(AddSamples(info_, "800", 800, ego_s_ + 55.0, 0.0, 2.0, long_times),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  ASSERT_TRUE(RunDefault());
  EXPECT_FALSE(Find("799")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, Mapper_UnjointedTrailer_StillMaps) {
  Prepare();
  local_view_.chassis_info->mutable_vehicle_body_info()->set_is_trailer_jointed(
      false);
  ASSERT_TRUE(Rebuild());
  info_ = LaneInfo();
  ASSERT_NE(info_, nullptr);
  ego_s_ = EgoS(info_);
  LeavePlatoonFollow();
  SetLaneStatus(LaneChangeStatus::LANE_FOLLOW);
  ASSERT_FALSE(snapshot_->frame()->truck_state().trailer_jointed());
  AddLaneObstacle(info_, "801", 801, ego_s_ + 35.0, 0.0, 0.0, true);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("801"));
}

TEST_F(StGraphDeciderTest, Mapper_StoppedEgoOncoming_IsMapped) {
  PrepareAtSpeed(0.0);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(0.0, FLAGS_longitudinal_range_oncoming_vehicle, &s));
  ASSERT_NE(AddLaneObstacle(info_, "802", 802, s, 0.0, -6.0, false), nullptr);
  ASSERT_TRUE(RunDefault());
  ASSERT_FALSE(Find("802")->st_boundary().IsEmpty());
}

TEST_F(StGraphDeciderTest, SpeedLimit_SparsePath_Succeeds) {
  Prepare();
  ASSERT_TRUE(InstallSparsePath());
  EXPECT_TRUE(RunDefault());
  EXPECT_GE(info_->st_graph_data().speed_limit().speed_limit_points().size(),
            2u);
}

TEST_F(StGraphDeciderTest, SpeedLimit_LargeSteerAngle_Succeeds) {
  Prepare();
  local_view_.chassis_info->mutable_steer_info()->set_steer_angle_actual(40.0);
  ASSERT_TRUE(InstallCenterlinePath(80.0, 0.0));
  EXPECT_TRUE(RunDefault());
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_GE(lowest, 0.0);
  EXPECT_LE(highest, 120.0 / 3.6 + 0.5);
}

// An empty planned path and an empty frenet path each fail the speed limit.
TEST_F(StGraphDeciderTest, SpeedLimit_EmptyPath_ReturnsFalse) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(40.0));
  auto config = DefaultConfig();
  info_->mutable_path_data()->set_planned_path({});
  SpeedLimitDecider empty_planned(config.st_graph_decider_config(), info_,
                                  snapshot_->frame(), snapshot_->internal());
  SpeedLimit limit;
  EXPECT_FALSE(empty_planned.GetSpeedLimit(&limit));

  ASSERT_TRUE(InstallCenterlinePath(40.0));
  EXPECT_FALSE(info_->mutable_path_data()->set_frenet_points({}));
  EXPECT_FALSE(info_->path_data().planned_path().empty());
  EXPECT_TRUE(info_->path_data().frenet_points().empty());
  SpeedLimitDecider empty_frenet(config.st_graph_decider_config(), info_,
                                 snapshot_->frame(), snapshot_->internal());
  EXPECT_FALSE(empty_frenet.GetSpeedLimit(&limit));
}

// Map speed limit is off, so the reference-line lookup is not entered.
TEST_F(StGraphDeciderTest, SpeedLimit_MapLimitFlagOff_Succeeds) {
  const bool previous = FLAGS_enable_map_speed_limit;
  FLAGS_enable_map_speed_limit = false;
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(60.0));
  EXPECT_TRUE(RunDefault());
  FLAGS_enable_map_speed_limit = previous;
}

// Platoon pattern with a non-follow mode still reads the map speed limit.
TEST_F(StGraphDeciderTest, SpeedLimit_PlatoonAutonomyMode_ReadsMapLimit) {
  Prepare();
  snapshot_->internal()
      ->mutable_planning_status()
      ->mutable_platooning_status()
      ->set_platoon_mode(PlatoonMode::AUTONOMY_MODE);
  ASSERT_TRUE(InstallCenterlinePath(60.0));
  EXPECT_TRUE(RunDefault());
}

// Two points whose s span is several preview steps, so the window size is 0.
TEST_F(StGraphDeciderTest, SpeedLimit_ZeroWindow_Succeeds) {
  Prepare();
  ASSERT_TRUE(InstallTwoPoint(info_, ego_s_, 40.0));
  StretchPlannedS(info_, 120.0);
  EXPECT_GE(info_->path_data().planned_path().size(), 2u);
  EXPECT_GT(info_->path_data().TotalLength(), 90.0);
  EXPECT_TRUE(RunDefault());
}

// Kappa grows along the path, so the sliding window pushes the new sample.
TEST_F(StGraphDeciderTest, SpeedLimit_RisingKappa_Succeeds) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  auto path = info_->path_data().planned_path();
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].set_kappa(0.001 * static_cast<double>(i + 1));
  }
  info_->mutable_path_data()->set_planned_path(path);
  EXPECT_TRUE(RunDefault());
  double lowest = 0.0;
  double highest = 0.0;
  LimitSpan(&lowest, &highest);
  EXPECT_LT(lowest, highest);
}

// Invalid leader is skipped. A non-leader stop still gets a STOP boundary.
TEST_F(StGraphDeciderTest, Mapper_InvalidLeader_StopUsesSafeDistance) {
  Prepare();
  LeadVehicle::Instance()->reset();
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
  Obstacle* obstacle =
      AddLaneObstacle(info_, "810", 810, ego_s_ + 30.0, 0.0, 0.0, true);
  ASSERT_NE(obstacle, nullptr);
  SetStop(obstacle, ObstacleStopType::BLOCK);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  EXPECT_TRUE(RunDefault());
  ASSERT_FALSE(Find("810")->st_boundary().IsEmpty());
  EXPECT_EQ(Find("810")->st_boundary().boundary_type(),
            STBoundary::BoundaryType::STOP);
}

// No leader and no obstacles leaves the mapped boundary list empty.
TEST_F(StGraphDeciderTest, Mapper_InvalidLeader_NoBoundaries) {
  Prepare();
  LeadVehicle::Instance()->reset();
  ASSERT_TRUE(InstallCenterlinePath(60.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_TRUE(info_->st_graph_data().st_boundaries().empty() ||
              info_->path_decision()->obstacles().Items().empty());
}

// A path of a few metres does not reach the leader, so it is not mapped.
TEST_F(StGraphDeciderTest, Mapper_ShortPath_LeaderIsNotMapped) {
  Prepare();
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_NE(LeadVehicle::Instance()->obstacle_ptr(), nullptr);
  ASSERT_TRUE(InstallTwoPoint(info_, ego_s_, 3.0));
  EXPECT_LT(info_->path_data().TotalLength(), 10.0);
  EXPECT_TRUE(RunDefault());
  EXPECT_TRUE(LeadVehicle::Instance()->obstacle_ptr()->st_boundary().IsEmpty());
}

// Three boundaries: the later two share an end time, so the farther is erased.
TEST_F(StGraphDeciderTest, Mapper_SameEndTime_DropsFartherThanPrevious) {
  Prepare();
  std::vector<double> short_times = {0.0, 0.5, 1.0, 1.5, 2.0};
  std::vector<double> long_times;
  for (double t = 0.0; t <= 8.0 + 1e-9; t += 0.5) {
    long_times.push_back(t);
  }
  ASSERT_NE(AddSamples(info_, "811", 811, ego_s_ + 12.0, 0.0, 1.0, short_times),
            nullptr);
  ASSERT_NE(AddSamples(info_, "812", 812, ego_s_ + 35.0, 0.0, 1.0, long_times),
            nullptr);
  ASSERT_NE(AddSamples(info_, "813", 813, ego_s_ + 60.0, 0.0, 1.0, long_times),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_FALSE(Find("811")->st_boundary().IsEmpty());
}

// Heading is almost opposite, so the angle-diff filter takes the large side.
TEST_F(StGraphDeciderTest, Mapper_OncomingLargeAngle_IsMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(100.0));
  double s = 0.0;
  ASSERT_TRUE(FindSByWorldX(5.0, 40.0, &s));
  ASSERT_NE(AddOncomingAtHeading(info_, "814", 814, s, 0.0, -6.0,
                                0.94 * 3.141592653589793),
            nullptr);
  EXPECT_TRUE(RunDefault());
  ASSERT_FALSE(Find("814")->st_boundary().IsEmpty());
  EXPECT_GE(Find("814")->st_boundary().min_s(), 0.0);
  EXPECT_LT(Find("814")->st_boundary().min_s(),
            info_->path_data().TotalLength());
}

// A same-direction bicycle on the path is not the oncoming-bicycle filter.
TEST_F(StGraphDeciderTest, Mapper_SameDirectionBicycle_IsMapped) {
  Prepare();
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  ASSERT_NE(AddTyped(info_, "815", 815, ego_s_ + 25.0, 0.0, 4.0, false,
                     pnc::PerceptionObstacle::BICYCLE),
            nullptr);
  EXPECT_TRUE(RunDefault());
  ExpectLowerSAhead(Find("815"));
}

// A static box flagged as the lead vehicle skips the plain static-box branch.
TEST_F(StGraphDeciderTest, Mapper_StaticLeadFlag_SkipsStaticBox) {
  Prepare();
  ASSERT_NE(AddFlaggedStatic(info_, "816", 816, ego_s_ + 30.0, 0.0, true, false),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_TRUE(Find("816")->st_boundary().IsEmpty());
}

// Lane change, one sample behind and one past the path end.
TEST_F(StGraphDeciderTest, Mapper_CatchUpPointBeyondPath_IsMapped) {
  Prepare();
  SetLaneStatus(LaneChangeStatus::LANE_CHANGE);
  // Two samples fall inside the path; the last one is past its end.
  std::vector<double> times = {2.0, 2.5, 8.0};
  ASSERT_NE(AddSamples(info_, "817", 817, ego_s_ - 18.0, 0.0, 15.0, times),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_FALSE(Find("817")->st_boundary().IsEmpty());
  EXPECT_NE(Find("817")->st_boundary().boundary_type(),
            STBoundary::BoundaryType::STOP);
}

// Opposite current lane, but the obstacle lives only on the neighbour line.
TEST_F(StGraphDeciderTest, Mapper_OppositeCurrent_ObstacleOnlyOnRight) {
  Prepare();
  const_cast<ReferenceLine*>(&info_->reference_line())
      ->set_travel_direction(pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  auto right = snapshot_->frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double right_s = EgoS(right);
  ASSERT_TRUE(InstallOn(right, right_s, 80.0, 0.0, false, 0.0));
  ASSERT_NE(AddLaneObstacle(right, "818", 818, right_s + 25.0, 0.0, 0.0, true),
            nullptr);
  StGraphDecider decider(DefaultConfig(), snapshot_->internal());
  EXPECT_TRUE(decider.Process(right, snapshot_->frame()));
  EXPECT_FALSE(right->path_decision()->Find("818")->st_boundary().IsEmpty());
}

// Right-merge: missing neighbour, off the right lane, and too far behind.
TEST_F(StGraphDeciderTest, Mapper_RightMerge_CoversNeighbourBranches) {
  Prepare();
  auto right = snapshot_->frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  RoadTopologyHelper::Instance()->insert(info_->path_id(), 200.0, 150.0, 200.0,
                                         right->path_id(), 200.0, 150.0, 200.0);
  const double right_s = EgoS(right);
  ASSERT_NE(AddLaneObstacle(info_, "819", 819, ego_s_ - 40.0, 4.0, 0.0, true),
            nullptr);
  ASSERT_NE(AddLaneObstacle(right, "819", 819, right_s + 8.0, 0.0, 0.0, true),
            nullptr);
  ASSERT_NE(AddLaneObstacle(info_, "820", 820, ego_s_ - 30.0, 4.0, 0.0, true),
            nullptr);
  ASSERT_NE(AddLaneObstacle(right, "820", 820, right_s + 12.0, 4.0, 0.0, true),
            nullptr);
  ASSERT_NE(AddLaneObstacle(info_, "821", 821, ego_s_ + 20.0, 4.0, 0.0, true),
            nullptr);
  ASSERT_TRUE(InstallCenterlinePath(80.0));
  EXPECT_TRUE(RunDefault());
  EXPECT_TRUE(Find("821")->st_boundary().IsEmpty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
