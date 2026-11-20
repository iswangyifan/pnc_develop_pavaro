#include "support/c_chain_fixture.h"

#include "tasks/task_factory.h"

namespace deepway {
namespace planning {
namespace test {

void CChainFixture::SetUp() {
  ASSERT_TRUE(runner_.Init(Record()));
  ASSERT_EQ(runner_.Run(nullptr, WarmupFrames()), WarmupFrames());
  local_view_ = runner_.feeder()->local_view();
  ASSERT_TRUE(Rebuild());
}

bool CChainFixture::Rebuild() {
  snapshot_ = std::make_unique<FrameSnapshot>();
  return snapshot_->Build(local_view_);
}

bool CChainFixture::RebuildWithoutObstacles() {
  local_view_.prediction_obstacles->clear_prediction_obstacle();
  return Rebuild();
}

bool CChainFixture::RebuildWithEgoSpeed(double speed) {
  local_view_.localization->mutable_linear_velocity()->set_x(speed);
  local_view_.localization->mutable_linear_acceleration()->set_x(0.0);
  local_view_.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
  // Median filter keeps 3 samples: feed it enough frames.
  for (int i = 0; i < 3; ++i) {
    if (!Rebuild()) {
      return false;
    }
  }
  return true;
}

void CChainFixture::SetPattern(PatternType pattern) {
  snapshot_->internal()
      ->mutable_planning_status()
      ->mutable_platooning_status()
      ->set_pattern_type(pattern);
}

std::shared_ptr<ReferenceLineInfo> CChainFixture::LaneInfo() {
  // Ego's own lane is the current reference line.
  if (auto current = snapshot_->frame()->GetCurrentReferenceLineInfo()) {
    return current;
  }
  for (auto& info : snapshot_->frame()->GetReferenceLineInfos()) {
    if (info->reference_line().platoon_property().type !=
        PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH) {
      return info;
    }
  }
  return nullptr;
}

double CChainFixture::EgoS(const std::shared_ptr<ReferenceLineInfo>& info) {
  pnc::SLPoint sl;
  const auto& p = info->planning_start_point().path_point();
  info->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl);
  return sl.s();
}

Obstacle* CChainFixture::AddLaneObstacle(
    const std::shared_ptr<ReferenceLineInfo>& info, const std::string& id,
    int perception_id, double s, double l, double speed, bool is_static,
    double length, double width, double lateral_speed) {
  const auto& line = info->reference_line();
  auto xy_at = [&](double s_at, double l_at, pnc::Vec2d* xy, double* theta) {
    pnc::SLPoint sl;
    sl.set_s(s_at);
    sl.set_l(l_at);
    line.SLToXY(sl, xy);
    *theta = line.GetReferencePoint(s_at).theta();
  };
  pnc::Vec2d xy;
  double theta = 0.0;
  xy_at(s, l, &xy, &theta);
  const double heading_offset = std::atan2(lateral_speed, speed);
  const double heading = (speed == 0.0 && lateral_speed == 0.0)
                             ? theta
                             : theta + heading_offset;
  const double total_speed = std::hypot(speed, lateral_speed);
  pnc::PerceptionObstacle perception;
  perception.set_id(perception_id);
  perception.set_type(pnc::PerceptionObstacle::VEHICLE);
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
  for (const auto& c : corners) {
    auto* pt = perception.add_polygon_point();
    pt->set_x(c.x());
    pt->set_y(c.y());
  }
  pnc::Trajectory trajectory;
  if (!is_static) {
    for (double t = 0.0; t <= 8.0 + 1e-9; t += 0.2) {
      double th = 0.0;
      pnc::Vec2d p;
      xy_at(s + speed * t, l + lateral_speed * t, &p, &th);
      auto* pt = trajectory.add_trajectory_point();
      pt->mutable_path_point()->set_x(p.x());
      pt->mutable_path_point()->set_y(p.y());
      pt->mutable_path_point()->set_theta(heading);
      pt->set_v(total_speed);
      pt->set_relative_time(t);
    }
  }
  Obstacle obstacle =
      is_static ? Obstacle(id, perception, true)
                : Obstacle(id, perception, trajectory, false,
                           ManeuverType::STRAIGHT);
  return info->AddObstacle(&obstacle);
}

std::shared_ptr<Task> CChainFixture::MakeTask(pnc::TaskType type) {
  return TaskFactory::CreateTask(type);
}

bool CChainFixture::RunChain(const std::shared_ptr<ReferenceLineInfo>& info,
                             const std::vector<pnc::TaskType>& types) {
  for (const auto type : types) {
    auto task = MakeTask(type);
    if (task == nullptr || !task->Process(info, snapshot_->frame())) {
      return false;
    }
  }
  return true;
}

std::vector<pnc::TaskType> CChainFixture::PathTasks() {
  return {pnc::LATERAL_SHIFT_DECIDER, pnc::PATH_BOUND_DECIDER,
          pnc::PATH_OPTIMIZER, pnc::PATH_DECIDER};
}

std::vector<pnc::TaskType> CChainFixture::SpeedTasks() {
  return {pnc::ST_GRAPH_DECIDER, pnc::SPEED_DECIDER, pnc::SPEED_OPTIMIZER};
}

std::vector<pnc::TaskType> CChainFixture::FullChain() {
  auto types = PathTasks();
  for (auto t : SpeedTasks()) {
    types.push_back(t);
  }
  return types;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
