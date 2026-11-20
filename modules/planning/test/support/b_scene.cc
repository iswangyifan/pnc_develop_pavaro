#include "support/b_scene.h"

#include <cmath>

#include "common/math/box2d.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {
namespace test {

bool BScene::Init(int warm_frames) {
  if (!runner_.Init("replay/l4_37376_lc_cancel.rec.gz")) {
    return false;
  }
  return runner_.Run(nullptr, warm_frames) == warm_frames;
}

void BScene::ClearObstacles() {
  local_view()->prediction_obstacles->clear_prediction_obstacle();
}

void BScene::AddObstacle(const Obs& obs) {
  auto* pred = local_view()->prediction_obstacles->add_prediction_obstacle();
  auto* p = pred->mutable_perception_obstacle();
  p->set_id(obs.id);
  p->mutable_position()->set_x(obs.x);
  p->mutable_position()->set_y(obs.y);
  p->set_heading(obs.heading);
  p->mutable_velocity()->set_x(obs.speed * std::cos(obs.heading));
  p->mutable_velocity()->set_y(obs.speed * std::sin(obs.heading));
  p->set_length(obs.length);
  p->set_width(obs.width);
  p->set_height(1.5);
  p->set_type(obs.type);
  p->set_sub_type(obs.sub_type);
  p->set_is_debug_obstacle(1);
  p->set_whole_ass_status(0);
  p->set_message_source(0);
  pnc::Box2d box(obs.x, obs.y, obs.heading, obs.length, obs.width);
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);
  for (const auto& c : corners) {
    auto* pt = p->add_polygon_point();
    pt->set_x(c.x());
    pt->set_y(c.y());
  }
  pred->set_is_static(obs.is_static);
  auto* traj = pred->add_prediction_trajectory();
  traj->set_probability(1.0);
  traj->set_maneuver_type(obs.is_static ? 1 : 2);
  for (int i = 0; i <= 16; ++i) {
    const double t = 0.5 * i;
    auto* tp = traj->mutable_trajectory()->add_trajectory_point();
    tp->mutable_path_point()->set_x(obs.x + obs.speed * t * std::cos(obs.heading));
    tp->mutable_path_point()->set_y(obs.y + obs.speed * t * std::sin(obs.heading));
    tp->mutable_path_point()->set_z(0.0);
    tp->mutable_path_point()->set_theta(obs.heading);
    tp->set_v(obs.speed);
    tp->set_a(0.0);
    tp->set_da(0.0);
    tp->set_relative_time(t);
  }
}

void BScene::AddOcc(const std::vector<std::pair<double, double>>& corners,
                    double speed) {
  auto* pred = local_view()->prediction_obstacles->add_prediction_obstacle();
  auto* p = pred->mutable_perception_obstacle();
  double cx = 0.0;
  double cy = 0.0;
  for (const auto& c : corners) {
    auto* pt = p->add_polygon_point();
    pt->set_x(c.first);
    pt->set_y(c.second);
    cx += c.first / corners.size();
    cy += c.second / corners.size();
  }
  p->set_id(-1);
  p->mutable_position()->set_x(cx);
  p->mutable_position()->set_y(cy);
  p->mutable_velocity()->set_x(speed);
  p->set_length(0.0);
  p->set_width(0.0);
  p->set_height(0.0);
  p->set_type(pnc::PerceptionObstacle::BARRIER);
  p->set_sub_type(pnc::PerceptionObstacle::ST_BARRIER);
  p->set_is_debug_obstacle(1);
  p->set_whole_ass_status(0);
  pred->set_is_static(true);
}

void BScene::AddOccBox(double x0, double x1, double y0, double y1) {
  AddOcc({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

bool BScene::Build() {
  auto* pred = local_view()->prediction_obstacles.get();
  // Identity pose transform, no time alignment.
  const auto pose = pnc::TruckStateProvider::localize_pose();
  pred->mutable_localization_pose()->set_x(pose.x);
  pred->mutable_localization_pose()->set_y(pose.y);
  pred->mutable_localization_pose()->set_theta(pose.heading);
  pred->clear_header();
  return snapshot_.Build(*local_view());
}

std::shared_ptr<ReferenceLineInfo> BScene::Line(const std::string& id) {
  return snapshot_.ReferenceLineInfoById(id);
}

void BScene::SetScenario(pnc::ScenarioType scenario, pnc::StageType stage) {
  status()->mutable_scenario_status()->set_scenario_type(scenario);
  status()->mutable_scenario_status()->set_stage_type(stage);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
