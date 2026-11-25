#include "support/scn_stage.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <shared_mutex>
#include <vector>

#include "common/gflags/global_gflags.h"
#include "common/math/box2d.h"
#include "common/obstacle/obstacle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/util/coordinate.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/platoon_instruction.h"
#include "scenarios/adaptive_cruise/adaptive_cruise_stage.h"
#include "scenarios/emergency_pull_over/stage_approach.h"
#include "scenarios/emergency_pull_over/stage_lane_change.h"
#include "scenarios/emergency_pull_over/stage_slow_down.h"
#include "scenarios/emergency_pull_over/stage_standby.h"
#include "scenarios/emergency_stop/stage_approach.h"
#include "scenarios/emergency_stop/stage_recenter.h"
#include "scenarios/emergency_stop/stage_standby.h"
#include "scenarios/integrated_cruise/integrated_cruise_stage.h"
#include "scenarios/interactive/interactive_stage.h"
#include "scenarios/lane_follow/lane_follow_stage.h"
#include "scenarios/platoon/platoon_autonomous_follow_stage.h"
#include "scenarios/platoon/platoon_follow_stage.h"
#include "scenarios/platoon_toll_gate/toll_gate_creep_stage.h"
#include "scenarios/platoon_toll_gate/toll_gate_stop_stage.h"
#include "scenarios/ramp/ramp_stage.h"
#include "scenarios/scenario_factory.h"
#include "scenarios/vehicle_follow/vehicle_follow_stage.h"

namespace deepway {
namespace planning {
namespace test {

bool ScnStage::Warm(int frames) {
  if (!driver_.Init("replay/l4_37376_lc_cancel.rec.gz")) {
    return false;
  }
  return driver_.Run(frames, nullptr, nullptr) == frames;
}

LocalView* ScnStage::view() { return driver_.feeder()->mutable_local_view(); }

bool ScnStage::Build() {
  if (!snapshot_.Build(driver_.feeder()->local_view())) {
    return false;
  }
  auto internal = snapshot_.internal();
  const auto& view = driver_.feeder()->local_view();
  PlatoonInstruction::Instance()->Update(*view.platoon_state,
                                         *view.lead_vehicles, internal);
  return frame() != nullptr;
}

Frame* ScnStage::frame() { return snapshot_.frame(); }

std::shared_ptr<PlanningInternal> ScnStage::internal() {
  return snapshot_.internal();
}

std::unique_ptr<Scenario> ScnStage::Make(pnc::ScenarioType type) {
  auto internal = snapshot_.internal();
  return ScenarioFactory::CreateScenario(type, internal);
}

bool ScnStage::LoadConfigFor(pnc::StageType stage_type) {
  const std::string* file = nullptr;
  switch (stage_type) {
    case pnc::StageType::EMERGENCY_STOP_RECENTER:
    case pnc::StageType::EMERGENCY_STOP_APPROACH:
    case pnc::StageType::EMERGENCY_STOP_STANDBY:
      file = &FLAGS_scenario_emergency_stop_config_file;
      break;
    case pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE:
    case pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN:
    case pnc::StageType::EMERGENCY_PULL_OVER_APPROACH:
    case pnc::StageType::EMERGENCY_PULL_OVER_STANDBY:
      file = &FLAGS_scenario_emergency_pull_over_config_file;
      break;
    case pnc::StageType::TOLL_GATE_CREEP_STAGE:
    case pnc::StageType::TOLL_GATE_STOP_STAGE:
      file = &FLAGS_scenario_platoon_toll_gate_config_file;
      break;
    case pnc::StageType::PLATOON_FOLLOW_STAGE:
    case pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE:
      file = &FLAGS_scenario_platoon_config_file;
      break;
    case pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE:
      file = &FLAGS_scenario_lane_follow_config_file;
      break;
    case pnc::StageType::RAMP_DEFAULT_STAGE:
      file = &FLAGS_scenario_ramp_config_file;
      break;
    case pnc::StageType::VEHICLE_FOLLOW_STAGE:
      file = &FLAGS_scenario_vehicle_follow_config_file;
      break;
    case pnc::StageType::ADAPTIVE_CRUISE_STAGE:
      file = &FLAGS_scenario_adaptive_cruise_config_file;
      break;
    case pnc::StageType::INTEGRATED_CRUISE_STAGE:
      file = &FLAGS_scenario_integrated_cruise_config_file;
      break;
    case pnc::StageType::INTERACTIVE_DEFAULT_STAGE:
      file = &FLAGS_scenario_interactive_config_file;
      break;
    default:
      return false;
  }
  held_config_.Clear();
  return Scenario::LoadConfig(*file, &held_config_);
}

std::unique_ptr<Stage> ScnStage::Open(pnc::StageType stage_type) {
  if (!LoadConfigFor(stage_type)) {
    return nullptr;
  }
  const pnc::StageConfig* stage_config = nullptr;
  for (const auto& cfg : held_config_.stage_config()) {
    if (cfg.stage_type() == stage_type) {
      stage_config = &cfg;
      break;
    }
  }
  if (stage_config == nullptr) {
    return nullptr;
  }
  auto internal = snapshot_.internal();
  std::unique_ptr<Stage> stage;
  switch (stage_type) {
    case pnc::StageType::EMERGENCY_STOP_RECENTER:
      stage.reset(new EmergencyStopStageRecenter(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_STOP_APPROACH:
      stage.reset(new EmergencyStopStageApproach(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_STOP_STANDBY:
      stage.reset(new EmergencyStopStageStandby(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE:
      stage.reset(new EmergencyPullOverStageLaneChange(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN:
      stage.reset(new EmergencyPullOverStageSlowDown(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_PULL_OVER_APPROACH:
      stage.reset(new EmergencyPullOverStageApproach(*stage_config, internal));
      break;
    case pnc::StageType::EMERGENCY_PULL_OVER_STANDBY:
      stage.reset(new EmergencyPullOverStageStandby(*stage_config, internal));
      break;
    case pnc::StageType::TOLL_GATE_CREEP_STAGE:
      stage.reset(new TollGateCreepStage(*stage_config, internal));
      break;
    case pnc::StageType::TOLL_GATE_STOP_STAGE:
      stage.reset(new TollGateStopStage(*stage_config, internal));
      break;
    case pnc::StageType::PLATOON_FOLLOW_STAGE:
      stage.reset(new PlatoonFollowStage(*stage_config, internal));
      break;
    case pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE:
      stage.reset(new PlatoonAutonomousFollowStage(*stage_config, internal));
      break;
    case pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE:
      stage.reset(new LaneFollowStage(*stage_config, internal));
      break;
    case pnc::StageType::RAMP_DEFAULT_STAGE:
      stage.reset(new RampStage(*stage_config, internal));
      break;
    case pnc::StageType::VEHICLE_FOLLOW_STAGE:
      stage.reset(new VehicleFollowStage(*stage_config, internal));
      break;
    case pnc::StageType::ADAPTIVE_CRUISE_STAGE:
      stage.reset(new AdaptiveCruiseStage(*stage_config, internal));
      break;
    case pnc::StageType::INTEGRATED_CRUISE_STAGE:
      stage.reset(new IntegratedCruiseStage(*stage_config, internal));
      break;
    case pnc::StageType::INTERACTIVE_DEFAULT_STAGE:
      stage.reset(new InteractiveStage(*stage_config, internal));
      break;
    default:
      return nullptr;
  }
  // Platoon / lane-follow / thin scenarios do not call SetScenarioConfig.
  if (stage_type == pnc::StageType::EMERGENCY_STOP_RECENTER ||
      stage_type == pnc::StageType::EMERGENCY_STOP_APPROACH ||
      stage_type == pnc::StageType::EMERGENCY_STOP_STANDBY ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_APPROACH ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_STANDBY ||
      stage_type == pnc::StageType::TOLL_GATE_CREEP_STAGE ||
      stage_type == pnc::StageType::TOLL_GATE_STOP_STAGE) {
    stage->SetScenarioConfig(&held_config_);
  }
  return stage;
}

Frame* ScnStage::MakeEmpty() {
  auto* view = driver_.feeder()->mutable_local_view();
  if (!pnc::TruckStateProvider::Update(*view->localization, *view->chassis_info,
                                       *view->trailer_detection)) {
    return nullptr;
  }
  empty_stitching_.assign(1, pnc::TrajectoryPoint());
  empty_stitching_[0].mutable_path_point()->set_x(0.0);
  empty_stitching_[0].mutable_path_point()->set_y(0.0);
  empty_stitching_[0].set_v(0.0);
  std::list<ReferenceLine> none;
  empty_frame_ = std::make_unique<Frame>();
  auto internal = snapshot_.internal();
  if (!empty_frame_->Init(pnc::Time::NowInSeconds(),
                          pnc::TruckStateProvider::GetTruckState(), none, *view,
                          internal, true, &empty_stitching_)) {
    empty_frame_.reset();
    return nullptr;
  }
  return empty_frame_.get();
}

void ScnStage::KeepNearestLane(LocalView* view) {
  auto* lanes = view->em_lanes->mutable_lane_info();
  int best = -1;
  double best_abs_y = std::numeric_limits<double>::infinity();
  for (int i = 0; i < lanes->size(); ++i) {
    const auto& points = lanes->Get(i).pts_center();
    if (points.empty()) {
      continue;
    }
    double nearest_x = std::numeric_limits<double>::infinity();
    double y_at_ego = 0.0;
    for (const auto& point : points) {
      if (std::fabs(point.x()) < nearest_x) {
        nearest_x = std::fabs(point.x());
        y_at_ego = point.y();
      }
    }
    if (std::fabs(y_at_ego) < best_abs_y) {
      best_abs_y = std::fabs(y_at_ego);
      best = i;
    }
  }
  if (best < 0) {
    return;
  }
  auto kept = lanes->Get(best);
  lanes->Clear();
  *lanes->Add() = kept;
}

bool ScnStage::PromoteNearestRightToLeft(LocalView* view) {
  if (!view || !view->em_lanes) {
    return false;
  }
  auto* lanes = view->em_lanes->mutable_lane_info();
  int ego = -1;
  double best_abs_y = std::numeric_limits<double>::infinity();
  std::vector<double> y_at_ego(lanes->size(), 0.0);
  for (int i = 0; i < lanes->size(); ++i) {
    const auto& points = lanes->Get(i).pts_center();
    if (points.empty()) {
      continue;
    }
    double nearest_x = std::numeric_limits<double>::infinity();
    for (const auto& point : points) {
      if (std::fabs(point.x()) < nearest_x) {
        nearest_x = std::fabs(point.x());
        y_at_ego[i] = point.y();
      }
    }
    if (std::fabs(y_at_ego[i]) < best_abs_y) {
      best_abs_y = std::fabs(y_at_ego[i]);
      ego = i;
    }
  }
  if (ego < 0 || lanes->size() < 2) {
    return false;
  }
  // Ego becomes the rightmost order. Every other lane is the next order up,
  // so the frame has a left neighbor and no right neighbor. A right neighbor
  // (including the platoon leader line) would return before the oncoming check.
  lanes->Mutable(ego)->set_lane_order(pnc::LaneOrder::FIRST_LANE);
  for (int i = 0; i < lanes->size(); ++i) {
    if (i == ego) {
      continue;
    }
    lanes->Mutable(i)->set_lane_order(pnc::LaneOrder::SECOND_LANE);
  }
  return true;
}

bool ScnStage::StackRightNeighbors(LocalView* view) {
  if (!view || !view->em_lanes) {
    return false;
  }
  auto* lanes = view->em_lanes->mutable_lane_info();
  int ego = -1;
  double best_abs_y = std::numeric_limits<double>::infinity();
  std::vector<std::pair<double, int>> others;
  for (int i = 0; i < lanes->size(); ++i) {
    const auto& points = lanes->Get(i).pts_center();
    if (points.empty()) {
      continue;
    }
    double nearest_x = std::numeric_limits<double>::infinity();
    double y = 0.0;
    for (const auto& point : points) {
      if (std::fabs(point.x()) < nearest_x) {
        nearest_x = std::fabs(point.x());
        y = point.y();
      }
    }
    if (std::fabs(y) < best_abs_y) {
      best_abs_y = std::fabs(y);
      ego = i;
    }
    others.emplace_back(std::fabs(y), i);
  }
  if (ego < 0 || lanes->size() < 2) {
    return false;
  }
  // Drop routing-link matching so a leader line, which is order FIRST and
  // not a routing match, can occupy the right-right slot.
  if (view->routing) {
    std::unique_lock<std::shared_mutex> lock(LocalView::routing_mutex);
    view->routing->clear_link_ids();
  }
  std::sort(others.begin(), others.end());
  lanes->Mutable(ego)->set_lane_order(pnc::LaneOrder::THIRD_LANE);
  bool wrote_right = false;
  bool wrote_right_right = false;
  for (const auto& item : others) {
    if (item.second == ego) {
      continue;
    }
    if (!wrote_right) {
      lanes->Mutable(item.second)->set_lane_order(pnc::LaneOrder::SECOND_LANE);
      wrote_right = true;
    } else if (!wrote_right_right) {
      lanes->Mutable(item.second)->set_lane_order(pnc::LaneOrder::FIRST_LANE);
      wrote_right_right = true;
    } else {
      lanes->Mutable(item.second)->set_lane_order(pnc::LaneOrder::FORTH_LANE);
    }
  }
  return wrote_right;
}

void ScnStage::ShiftCenterY(LocalView* view, double dy) {
  auto* lanes = view->em_lanes.get();
  for (auto& lane : *lanes->mutable_lane_info()) {
    for (auto& point : *lane.mutable_pts_center()) {
      point.set_y(point.y() + dy);
    }
    for (auto& unit : *lane.mutable_hdmap_lane_data()) {
      for (auto& point : *unit.mutable_left_linemarking()->mutable_pts_vehicle_coord()) {
        point.set_y(point.y() + dy);
      }
      for (auto& point : *unit.mutable_right_linemarking()->mutable_pts_vehicle_coord()) {
        point.set_y(point.y() + dy);
      }
    }
  }
  for (auto& mark : *lanes->mutable_lane_mark()) {
    for (auto& point : *mark.mutable_pts_vehicle_coord()) {
      point.set_y(point.y() + dy);
    }
    if (mark.has_curve_vehicle_coord()) {
      auto* curve = mark.mutable_curve_vehicle_coord();
      curve->set_c0(curve->c0() + static_cast<float>(dy));
    }
  }
}

double ScnStage::CurrentL(Frame* frame) {
  auto info = frame->GetCurrentReferenceLineInfo();
  if (!info) {
    return 0.0;
  }
  pnc::SLPoint sl;
  const auto& point = frame->planning_start_point().path_point();
  info->reference_line().XYToSL(pnc::Vec2d(point.x(), point.y()), &sl);
  return sl.l();
}

double ScnStage::EgoSpeed(Frame* frame) {
  auto info = frame->GetCurrentReferenceLineInfo();
  if (!info) {
    return 0.0;
  }
  return info->truck_state().tractor_state().linear_velocity();
}

double ScnStage::EgoEndS(Frame* frame) {
  auto info = frame->GetCurrentReferenceLineInfo();
  if (!info) {
    return 0.0;
  }
  return info->tractor_sl_boundary().end_s();
}

ReferenceLine* ScnStage::MutableLine(
    const std::shared_ptr<ReferenceLineInfo>& info) {
  if (!info) {
    return nullptr;
  }
  return const_cast<ReferenceLine*>(&info->reference_line());
}

void ScnStage::PushObstaclesOffLanes(Frame* frame,
                                    const std::vector<std::string>& keep) {
  if (!frame) {
    return;
  }
  for (const auto& info : frame->GetReferenceLineInfos()) {
    if (!info || !info->path_decision()) {
      continue;
    }
    for (const auto* item : info->path_decision()->obstacles().Items()) {
      if (std::find(keep.begin(), keep.end(), item->id()) != keep.end()) {
        continue;
      }
      Obstacle* obstacle = info->path_decision()->Find(item->id());
      if (!obstacle) {
        continue;
      }
      SLBoundary boundary = obstacle->sl_boundary();
      boundary.set_start_l(40.0);
      boundary.set_end_l(42.0);
      obstacle->set_sl_boundary(boundary);
    }
  }
}

bool ScnStage::PlaceOnLine(LocalView* view, Frame* frame,
                           const std::shared_ptr<ReferenceLineInfo>& host,
                           int perception_id, double s, double l,
                           double along_speed, double cross_speed,
                           double heading_offset, bool is_static,
                           pnc::PerceptionObstacle::Type type) {
  if (!view || !view->prediction_obstacles || !frame || !host) {
    return false;
  }
  const auto& line = host->reference_line();
  pnc::SLPoint sl;
  sl.set_s(s);
  sl.set_l(l);
  pnc::Vec2d xy;
  if (!line.SLToXY(sl, &xy)) {
    return false;
  }
  const double lane_theta = line.GetReferencePoint(s).theta();
  const double heading = lane_theta + heading_offset;
  const bool pedestrian = type == pnc::PerceptionObstacle::PEDESTRIAN;
  const double length = pedestrian ? 0.8 : 4.5;
  const double width = pedestrian ? 0.6 : 2.0;
  // Velocity stays in the planning frame. Position and heading are stored in
  // the prediction frame, because CreateObstacles propagates those only.
  const double vx = along_speed * std::cos(heading) -
                     cross_speed * std::sin(lane_theta);
  const double vy = along_speed * std::sin(heading) +
                     cross_speed * std::cos(lane_theta);
  pnc::PathPoint pose;
  pose.set_x(xy.x());
  pose.set_y(xy.y());
  pose.set_theta(heading);
  pnc::Box2d box(xy, heading, length, width);
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);
  if (!FLAGS_use_utm_coordinate) {
    const auto& stored = view->prediction_obstacles->localization_pose();
    pnc::LocalizePose from;
    from.x = stored.x();
    from.y = stored.y();
    from.heading = stored.theta();
    const pnc::LocalizePose to = pnc::TruckStateProvider::localize_pose();
    pnc::PathPointPropagate(to, from, &pose);
    for (auto& corner : corners) {
      double cx = corner.x();
      double cy = corner.y();
      double theta = heading;
      pnc::PathPointPropagate(to, from, &cx, &cy, &theta);
      corner.set_x(cx);
      corner.set_y(cy);
    }
  }
  std::unique_lock<std::shared_mutex> lock(
      LocalView::prediction_obstacles_mutex);
  auto* prediction = view->prediction_obstacles->add_prediction_obstacle();
  prediction->set_is_static(is_static);
  auto* perception = prediction->mutable_perception_obstacle();
  perception->set_id(perception_id);
  perception->set_type(type);
  perception->set_is_debug_obstacle(1);
  perception->set_whole_ass_status(0);
  perception->mutable_position()->set_x(pose.x());
  perception->mutable_position()->set_y(pose.y());
  perception->set_heading(pose.theta());
  perception->set_length(length);
  perception->set_width(width);
  perception->set_height(1.5);
  perception->mutable_velocity()->set_x(vx);
  perception->mutable_velocity()->set_y(vy);
  for (const auto& corner : corners) {
    auto* point = perception->add_polygon_point();
    point->set_x(corner.x());
    point->set_y(corner.y());
  }
  return true;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
