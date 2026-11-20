#include "support/pipe_replay.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "common/math/box2d.h"
#include "common/math/vec2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning_status.pb.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

bool PipeReplay::Open(const PipeClip& clip) {
  clip_ = clip;
  if (clip.record == nullptr || clip.warm_frames <= 0) {
    return false;
  }
  if (!runner_.Init(clip.record)) {
    return false;
  }
  return runner_.Run(nullptr, clip.warm_frames) == clip.warm_frames;
}

LocalView* PipeReplay::view() { return runner_.feeder()->mutable_local_view(); }

bool PipeReplay::ClearObstacles() {
  auto* pred = view()->prediction_obstacles.get();
  if (pred == nullptr) {
    return false;
  }
  pred->clear_prediction_obstacle();
  return true;
}

bool PipeReplay::AddBox(int id, double x, double y, double heading,
                        double length, double width, double speed,
                        bool is_static) {
  auto* pred = view()->prediction_obstacles.get();
  if (pred == nullptr) {
    return false;
  }
  auto* item = pred->add_prediction_obstacle();
  auto* perception = item->mutable_perception_obstacle();
  perception->set_id(id);
  perception->mutable_position()->set_x(x);
  perception->mutable_position()->set_y(y);
  perception->set_heading(heading);
  perception->mutable_velocity()->set_x(speed * std::cos(heading));
  perception->mutable_velocity()->set_y(speed * std::sin(heading));
  perception->set_length(length);
  perception->set_width(width);
  perception->set_height(1.5);
  perception->set_type(pnc::PerceptionObstacle::VEHICLE);
  perception->set_sub_type(pnc::PerceptionObstacle::ST_CAR);
  perception->set_is_debug_obstacle(1);
  perception->set_whole_ass_status(0);
  pnc::Box2d box(x, y, heading, length, width);
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);
  for (const auto& corner : corners) {
    auto* point = perception->add_polygon_point();
    point->set_x(corner.x());
    point->set_y(corner.y());
  }
  item->set_is_static(is_static);
  auto* traj = item->add_prediction_trajectory();
  traj->set_probability(1.0);
  traj->set_maneuver_type(is_static ? 1 : 2);
  for (int i = 0; i <= 16; ++i) {
    const double t = 0.5 * i;
    auto* tp = traj->mutable_trajectory()->add_trajectory_point();
    tp->mutable_path_point()->set_x(x + speed * t * std::cos(heading));
    tp->mutable_path_point()->set_y(y + speed * t * std::sin(heading));
    tp->mutable_path_point()->set_z(0.0);
    tp->mutable_path_point()->set_theta(heading);
    tp->set_v(speed);
    tp->set_a(0.0);
    tp->set_da(0.0);
    tp->set_relative_time(t);
  }
  return true;
}

bool PipeReplay::AddOcc(const std::vector<std::pair<double, double>>& corners) {
  if (corners.size() < 3) {
    return false;
  }
  auto* pred = view()->prediction_obstacles.get();
  if (pred == nullptr) {
    return false;
  }
  auto* item = pred->add_prediction_obstacle();
  auto* perception = item->mutable_perception_obstacle();
  double cx = 0.0;
  double cy = 0.0;
  for (const auto& corner : corners) {
    auto* point = perception->add_polygon_point();
    point->set_x(corner.first);
    point->set_y(corner.second);
    cx += corner.first;
    cy += corner.second;
  }
  cx /= static_cast<double>(corners.size());
  cy /= static_cast<double>(corners.size());
  perception->set_id(-1);
  perception->mutable_position()->set_x(cx);
  perception->mutable_position()->set_y(cy);
  perception->mutable_velocity()->set_x(0.0);
  perception->mutable_velocity()->set_y(0.0);
  perception->set_length(0.0);
  perception->set_width(0.0);
  perception->set_height(0.0);
  perception->set_type(pnc::PerceptionObstacle::BARRIER);
  perception->set_sub_type(pnc::PerceptionObstacle::ST_BARRIER);
  perception->set_is_debug_obstacle(1);
  perception->set_whole_ass_status(0);
  item->set_is_static(true);
  return true;
}

bool PipeReplay::Build(FrameSnapshot* snapshot) {
  if (snapshot == nullptr) {
    return false;
  }
  auto* pred = runner_.feeder()->mutable_local_view()->prediction_obstacles.get();
  if (pred == nullptr) {
    return false;
  }
  // Identity transform, and no prediction-time shift of the box we just added.
  const auto pose = pnc::TruckStateProvider::localize_pose();
  pred->mutable_localization_pose()->set_x(pose.x);
  pred->mutable_localization_pose()->set_y(pose.y);
  pred->mutable_localization_pose()->set_theta(pose.heading);
  pred->clear_header();
  return snapshot->Build(runner_.feeder()->local_view());
}

void PipeReplay::Stamp(PlanningInternal* internal, const PipeClip& clip) {
  if (internal == nullptr) {
    return;
  }
  auto* status = internal->mutable_planning_status()->mutable_scenario_status();
  status->set_scenario_type(clip.scenario);
  status->set_stage_type(clip.stage);
}

std::shared_ptr<ReferenceLineInfo> PipeReplay::Current(Frame* frame) {
  if (frame == nullptr) {
    return nullptr;
  }
  auto accept = [](const std::shared_ptr<ReferenceLineInfo>& info) {
    return info != nullptr &&
           info->reference_line().platoon_property().type !=
               PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH;
  };
  if (accept(frame->GetCurrentReferenceLineInfo())) {
    return frame->GetCurrentReferenceLineInfo();
  }
  for (auto& info : frame->GetReferenceLineInfos()) {
    if (accept(info)) {
      return info;
    }
  }
  return frame->GetCurrentReferenceLineInfo();
}

bool PipeTask::OpenClip(const PipeClip& clip) {
  clip_ = clip;
  if (!replay_.Open(clip) || !replay_.ClearObstacles() || !Rebuild()) {
    return false;
  }
  return Current() != nullptr;
}

bool PipeTask::Load(pnc::TaskType type) {
  return PlanningTestEnv::DefaultTaskConfig(type, &config_);
}

bool PipeTask::Rebuild() {
  if (!replay_.Build(&snapshot_)) {
    return false;
  }
  PipeReplay::Stamp(snapshot_.internal().get(), clip_);
  return true;
}

std::shared_ptr<ReferenceLineInfo> PipeTask::Current() {
  return PipeReplay::Current(snapshot_.frame());
}

bool PipeTask::AddBoxAt(double s, double l, int id, double length,
                        double width) {
  auto info = Current();
  if (info == nullptr) {
    return false;
  }
  pnc::SLPoint sl;
  sl.set_s(s);
  sl.set_l(l);
  pnc::Vec2d xy;
  if (!info->reference_line().SLToXY(sl, &xy)) {
    return false;
  }
  const double heading = info->reference_line().GetReferencePoint(s).theta();
  return replay_.AddBox(id, xy.x(), xy.y(), heading, length, width, 0.0, true);
}

bool PipeTask::PutBox(double s, double l, int id, double length, double width) {
  return replay_.ClearObstacles() && AddBoxAt(s, l, id, length, width) &&
         Rebuild();
}

bool PipeTask::PutOcc(double s, double l, double length, double width) {
  auto info = Current();
  if (info == nullptr) {
    return false;
  }
  const double half_length = length * 0.5;
  const double half_width = width * 0.5;
  const double ds[4] = {-half_length, -half_length, half_length, half_length};
  const double dl[4] = {-half_width, half_width, half_width, -half_width};
  std::vector<std::pair<double, double>> corners;
  for (int i = 0; i < 4; ++i) {
    pnc::SLPoint sl;
    sl.set_s(s + ds[i]);
    sl.set_l(l + dl[i]);
    pnc::Vec2d xy;
    if (!info->reference_line().SLToXY(sl, &xy)) {
      return false;
    }
    corners.emplace_back(xy.x(), xy.y());
  }
  return replay_.ClearObstacles() && replay_.AddOcc(corners) && Rebuild();
}

void PipeTask::StampLaneFollow() {
  auto* lane = snapshot_.internal()
                   ->mutable_planning_status()
                   ->mutable_lane_change_status();
  lane->set_status(LaneChangeStatus::LANE_FOLLOW);
  lane->set_turn_signal(pnc::TurnSignal::TURN_NONE);
}

const Obstacle* PipeTask::Find(const std::string& id) {
  auto info = PipeReplay::Current(snapshot_.frame());
  if (info == nullptr || info->path_decision() == nullptr) {
    return nullptr;
  }
  return info->path_decision()->Find(id);
}

double PipeTask::EgoS(const ReferenceLineInfo& info) {
  pnc::SLPoint sl;
  const auto& start = info.planning_start_point().path_point();
  info.reference_line().XYToSL(pnc::Vec2d(start.x(), start.y()), &sl);
  return sl.s();
}

bool PipeTask::InstallCenterline(ReferenceLineInfo* info, double horizon,
                                 double lateral) {
  if (info == nullptr) {
    return false;
  }
  const auto& line = info->reference_line();
  const double ego_s = EgoS(*info);
  const double end = std::min(ego_s + horizon, line.length() - 1.0);
  if (!(end > ego_s + 5.0)) {
    return false;
  }
  std::vector<pnc::PathPoint> refs;
  std::vector<pnc::FrenetFramePoint> frenet;
  double prev_s = -1e9;
  for (double s = ego_s; s <= end; s += 1.0) {
    const auto ref = line.GetReferencePoint(s);
    if (ref.s() <= prev_s + 0.1) {
      break;
    }
    prev_s = ref.s();
    refs.push_back(ref);
    pnc::FrenetFramePoint point;
    point.set_s(s);
    point.set_l(lateral);
    frenet.push_back(point);
  }
  if (frenet.size() < 2) {
    return false;
  }
  info->mutable_path_data()->set_reference_points(refs);
  return info->mutable_path_data()->set_frenet_points(frenet);
}

void PipeTask::SetFrenetSpan(ReferenceLineInfo* info, double s0, double s1) {
  std::vector<pnc::FrenetFramePoint> points;
  if (s1 < s0) {
    return;
  }
  for (double s = s0; s <= s1; s += 1.0) {
    pnc::FrenetFramePoint point;
    point.set_s(s);
    point.set_l(0.0);
    points.push_back(point);
  }
  info->mutable_path_data()->set_frenet_points(points);
}

bool PipeTask::HasStopWall(const ReferenceLineInfo& info,
                           const std::string& prefix) {
  const Obstacle* obstacle =
      info.path_decision().Find(prefix + info.reference_line().id());
  return obstacle != nullptr && obstacle->longitudinal_decision().has_stop();
}

void PipeTask::ExpectSane(const SpeedData& data) {
  ASSERT_GE(data.size(), 2u);
  EXPECT_NEAR(data.front().t(), 0.0, 1e-6);
  EXPECT_NEAR(data.front().s(), 0.0, 1e-3);
  for (size_t i = 1; i < data.size(); ++i) {
    EXPECT_GT(data[i].t(), data[i - 1].t());
    EXPECT_GE(data[i].s(), data[i - 1].s() - 1e-2);
    EXPECT_GE(data[i].v(), -1e-3);
    EXPECT_TRUE(std::isfinite(data[i].s()));
    EXPECT_TRUE(std::isfinite(data[i].v()));
  }
}

bool PipeTask::StaysBehind(const SpeedData& data, double limit_s) {
  if (data.size() < 2 || !(limit_s > 0.0)) {
    return false;
  }
  for (const auto& point : data) {
    if (!(point.s() < limit_s)) {
      return false;
    }
  }
  return true;
}

std::pair<double, double> PipeTask::BoundAt(const PathBoundary& boundary,
                                            double s) {
  const auto& samples = boundary.obstacle_boundary();
  if (samples.empty() || boundary.delta_s() <= 0.0) {
    return {0.0, 0.0};
  }
  int idx = static_cast<int>(std::lround((s - boundary.start_s()) /
                                         boundary.delta_s()));
  if (idx < 0) {
    idx = 0;
  }
  if (idx >= static_cast<int>(samples.size())) {
    idx = static_cast<int>(samples.size()) - 1;
  }
  return samples[idx];
}

bool PipeTask::ContainsEgo(const PathBoundary& boundary, double ego_l) {
  if (boundary.obstacle_boundary().empty()) {
    return false;
  }
  const auto& front = boundary.obstacle_boundary().front();
  return ego_l > front.first && ego_l < front.second;
}

PathBoundary PipeTask::WideCorridor(const ReferenceLineInfo& info,
                                    double half_width,
                                    const std::string& label) {
  const double ego_s = EgoS(info);
  const auto& points = info.reference_line().reference_points();
  const double s0 = points.empty() ? ego_s : points.front().s();
  const double s1 = points.empty() ? ego_s + 40.0 : points.back().s();
  const double start_s = std::max(s0, ego_s - 2.0);
  const double end_s = std::min(s1, std::max(start_s + 20.0, ego_s + 40.0));
  constexpr double kDelta = 0.5;
  const int n = std::max(2, static_cast<int>((end_s - start_s) / kDelta) + 1);
  std::vector<std::pair<double, double>> samples(n, {-half_width, half_width});
  PathBoundary boundary(start_s, kDelta, samples, samples);
  boundary.set_label(label);
  return boundary;
}

PathBoundary PipeTask::InvertedCorridor(const ReferenceLineInfo& info) {
  PathBoundary boundary = WideCorridor(info, 1.0, "regular");
  std::vector<std::pair<double, double>> inverted(boundary.path_boundary().size(),
                                                  {1.0, -1.0});
  if (inverted.size() < 2) {
    inverted.assign(2, {1.0, -1.0});
    boundary.set_delta_s(0.5);
  }
  boundary.set_lane_boundary(inverted);
  boundary.set_obstacle_boundary(inverted);
  boundary.set_path_boundary(inverted);
  boundary.set_label("regular");
  return boundary;
}

void PipeTask::Install(ReferenceLineInfo* info, const PathBoundary& boundary) {
  auto* bounds = info->mutable_path_boundary();
  bounds->clear();
  bounds->push_back(boundary);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
