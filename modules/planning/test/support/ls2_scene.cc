#include "support/ls2_scene.h"

#include <cmath>
#include <mutex>

#include "common/math/box2d.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {
namespace test {

bool Ls2Scene::Open(const std::string& record) {
  record_ = record;
  opened_ = runner_.Init(record_);
  return opened_;
}

bool Ls2Scene::Warm(int nominal, pnc::StageType stage, bool sync_runtime) {
  if (!opened_ && !Open(record_)) {
    return false;
  }
  entry_frame_ = -1;
  trace_.clear();
  int last_stage = -2;
  LocalView captured;
  const double t0 = static_cast<double>(runner_.record().start_ns()) * 1e-9;
  bool clock_ok = true;
  const int scanned = runner_.Run(
      [&](const PlanningReplayRunner::FrameResult& frame) {
        const double rel = frame.t - t0;
        if (std::fabs(rel - frame.index * 0.1) > 1e-4) {
          clock_ok = false;
        }
        const int stage_now = frame.trajectory->scenario_status().stage_type();
        if (stage_now != last_stage) {
          trace_ += "[f" + std::to_string(frame.index) + " st" +
                    std::to_string(stage_now) + "] ";
          last_stage = stage_now;
        }
        const int delta = frame.index - nominal;
        if (entry_frame_ < 0 && stage_now == static_cast<int>(stage) &&
            delta <= 5 && delta >= -5) {
          entry_frame_ = frame.index;
          captured = *frame.local_view;
        }
      },
      nominal + 6);
  if (!clock_ok || entry_frame_ < 0 || scanned <= 0) {
    return false;
  }
  if (!sync_runtime) {
    // The scan ends up to five frames later. Put the entry view back.
    *view() = captured;
    return true;
  }
  // A second pass stops on the entry frame. Planning is reconstructed so the
  // singleton timeline is the same as a run that never went past that frame.
  if (!runner_.Init(record_)) {
    return false;
  }
  return runner_.Run(nullptr, entry_frame_ + 1) == entry_frame_ + 1;
}

LocalView* Ls2Scene::view() { return runner_.feeder()->mutable_local_view(); }

bool Ls2Scene::Build(bool align_pose) {
  auto* live = view();
  if (align_pose && live->prediction_obstacles && live->localization &&
      live->chassis_info && live->trailer_detection) {
    pnc::TruckStateProvider::Update(*live->localization, *live->chassis_info,
                                    *live->trailer_detection);
    const auto pose = pnc::TruckStateProvider::localize_pose();
    auto* pred = live->prediction_obstacles.get();
    pred->mutable_localization_pose()->set_x(pose.x);
    pred->mutable_localization_pose()->set_y(pose.y);
    pred->mutable_localization_pose()->set_theta(pose.heading);
  }
  if (!snapshot_.Build(*live)) {
    current_.reset();
    return false;
  }
  current_ = snapshot_.frame()->GetCurrentReferenceLineInfo();
  return current_ != nullptr;
}

Frame* Ls2Scene::frame() { return snapshot_.frame(); }

const std::shared_ptr<PlanningInternal>& Ls2Scene::internal() {
  return snapshot_.internal();
}

double Ls2Scene::EgoS() const {
  pnc::SLPoint sl;
  const auto& point = current_->planning_start_point().path_point();
  current_->reference_line().XYToSL(pnc::Vec2d(point.x(), point.y()), &sl);
  return sl.s();
}

void Ls2Scene::ClearObstacles() {
  if (view()->prediction_obstacles) {
    view()->prediction_obstacles->clear_prediction_obstacle();
  }
}

bool Ls2Scene::PutBox(const Box& box, double x, double y, double heading,
                      double lane_theta) {
  const double along = box.is_static ? 0.0 : box.along_speed;
  const double cross = box.is_static ? 0.0 : box.cross_speed;
  const double vx = along * std::cos(heading) - cross * std::sin(lane_theta);
  const double vy = along * std::sin(heading) + cross * std::cos(lane_theta);
  std::unique_lock<std::shared_mutex> lock(LocalView::prediction_obstacles_mutex);
  auto* pred = view()->prediction_obstacles->add_prediction_obstacle();
  auto* perception = pred->mutable_perception_obstacle();
  perception->set_id(box.id);
  perception->mutable_position()->set_x(x);
  perception->mutable_position()->set_y(y);
  perception->set_heading(heading);
  perception->mutable_velocity()->set_x(vx);
  perception->mutable_velocity()->set_y(vy);
  perception->set_length(box.length);
  perception->set_width(box.width);
  perception->set_height(1.5);
  perception->set_type(box.type);
  perception->set_sub_type(pnc::PerceptionObstacle::ST_CAR);
  perception->set_is_debug_obstacle(1);
  perception->set_whole_ass_status(0);
  perception->set_message_source(0);
  if (box.length > 0.0 && box.width > 0.0) {
    pnc::Box2d body(x, y, heading, box.length, box.width);
    std::vector<pnc::Vec2d> corners;
    body.GetAllCorners(&corners);
    for (const auto& corner : corners) {
      auto* point = perception->add_polygon_point();
      point->set_x(corner.x());
      point->set_y(corner.y());
    }
  }
  pred->set_is_static(box.is_static);
  auto* traj = pred->add_prediction_trajectory();
  traj->set_probability(1.0);
  traj->set_maneuver_type(box.is_static ? 1 : 2);
  const double speed = std::hypot(vx, vy);
  for (int i = 0; i <= 16; ++i) {
    const double t = 0.5 * i;
    auto* tp = traj->mutable_trajectory()->add_trajectory_point();
    tp->mutable_path_point()->set_x(x + vx * t);
    tp->mutable_path_point()->set_y(y + vy * t);
    tp->mutable_path_point()->set_z(0.0);
    tp->mutable_path_point()->set_theta(heading);
    tp->set_v(speed);
    tp->set_a(0.0);
    tp->set_da(0.0);
    tp->set_relative_time(t);
  }
  return true;
}

bool Ls2Scene::AddBox(const Box& box) {
  if (!current_) {
    return false;
  }
  const auto& line = current_->reference_line();
  pnc::SLPoint sl;
  sl.set_s(box.s);
  sl.set_l(box.l);
  pnc::Vec2d xy;
  if (!line.SLToXY(sl, &xy)) {
    return false;
  }
  const double lane_theta = line.GetReferencePoint(box.s).theta();
  return PutBox(box, xy.x(), xy.y(), lane_theta + box.heading_offset, lane_theta);
}

bool Ls2Scene::AddBeside(int id, double s, bool left, double gap, double along_speed,
                         double heading_offset, bool is_static, double length,
                         double width, pnc::PerceptionObstacle::Type type) {
  if (!current_) {
    return false;
  }
  double left_width = 1.8;
  double right_width = 1.8;
  current_->reference_line().GetLaneWidth(s, &left_width, &right_width);
  const double half = width * 0.5;
  Box box;
  box.id = id;
  box.s = s;
  box.l = left ? left_width + gap + half : -(right_width + gap + half);
  box.along_speed = along_speed;
  box.heading_offset = heading_offset;
  box.is_static = is_static;
  box.length = length;
  box.width = width;
  box.type = type;
  return AddBox(box);
}

bool Ls2Scene::AddOcc(double s, double l, double length, double width) {
  if (!current_) {
    return false;
  }
  const auto& line = current_->reference_line();
  pnc::SLPoint sl;
  sl.set_s(s);
  sl.set_l(l);
  pnc::Vec2d xy;
  if (!line.SLToXY(sl, &xy)) {
    return false;
  }
  const double heading = line.GetReferencePoint(s).theta();
  pnc::Box2d body(xy.x(), xy.y(), heading, length, width);
  std::vector<pnc::Vec2d> corners;
  body.GetAllCorners(&corners);
  std::unique_lock<std::shared_mutex> lock(LocalView::prediction_obstacles_mutex);
  auto* pred = view()->prediction_obstacles->add_prediction_obstacle();
  auto* perception = pred->mutable_perception_obstacle();
  perception->set_id(-1);
  perception->mutable_position()->set_x(xy.x());
  perception->mutable_position()->set_y(xy.y());
  perception->mutable_velocity()->set_x(0.0);
  perception->mutable_velocity()->set_y(0.0);
  perception->set_length(0.0);
  perception->set_width(0.0);
  perception->set_height(0.0);
  perception->set_heading(heading);
  perception->set_type(pnc::PerceptionObstacle::BARRIER);
  perception->set_is_debug_obstacle(1);
  perception->set_whole_ass_status(0);
  for (const auto& corner : corners) {
    auto* point = perception->add_polygon_point();
    point->set_x(corner.x());
    point->set_y(corner.y());
  }
  pred->set_is_static(true);
  return true;
}

void Ls2Scene::SetScenario(pnc::ScenarioType scenario, pnc::StageType stage) {
  auto* status = internal()->mutable_planning_status()->mutable_scenario_status();
  status->set_scenario_type(scenario);
  status->set_stage_type(stage);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
