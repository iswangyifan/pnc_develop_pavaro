/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/obstacle/obstacle.h"

#include "common/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/math/polygon2d.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/gflags/global_gflags.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

namespace {
const double kStBoundaryDeltaS = 0.2;        // meters
const double kStBoundarySparseDeltaS = 1.0;  // meters
const double kStBoundaryDeltaT = 0.05;       // seconds
const double kOccStaticSpeed = 0.5;          // m/s
}  // namespace


Obstacle::Obstacle(const std::string& id,
                   const pnc::PerceptionObstacle& perception_obstacle,
                   const bool is_static,
                   const bool is_lead_vehicle,
                   const bool is_occ)
    : id_(id),
      perception_id_(perception_obstacle.id()),
      perception_obstacle_(perception_obstacle),
      is_lead_vehicle_(is_lead_vehicle),
      is_occ_(is_occ),
      bounding_box_(perception_obstacle_.position().x(),
                    perception_obstacle_.position().y(),
                    perception_obstacle_.heading(),
                    perception_obstacle_.length(),
                    perception_obstacle_.width()) {
  polygon_ = BuildConvexPolygon(perception_obstacle);
  use_polygon_geometry_ = is_occ_;
  is_static_ = is_static;
  is_virtual_ = (perception_obstacle.id() < 0);

  if (is_lead_vehicle) {
    // platoon
    speed_ = perception_obstacle.velocity().x() *
                 std::cos(perception_obstacle.heading()) +
             perception_obstacle.velocity().y() *
                 std::sin(perception_obstacle.heading());
    acceleration_ = perception_obstacle.acceleration().x() *
                        std::cos(perception_obstacle.heading()) +
                    perception_obstacle.acceleration().y() *
                        std::sin(perception_obstacle.heading());
  } else {
    // em obstacle
    double heading = std::atan2(perception_obstacle.velocity().y(),
                                perception_obstacle.velocity().x());
    speed_ = perception_obstacle.velocity().x() * std::cos(heading) +
             perception_obstacle.velocity().y() * std::sin(heading);
    acceleration_ =
        perception_obstacle.acceleration().x() * std::cos(heading) +
        perception_obstacle.acceleration().y() * std::sin(heading);
  }
}

Obstacle::Obstacle(const std::string& id,
                   const pnc::PerceptionObstacle& perception_obstacle,
                   const pnc::Trajectory& trajectory,
                   const bool is_static,
                   const uint32_t maneuver_type,
                   const bool is_lead_vehicle,
                   const bool is_occ)
    : Obstacle(id, perception_obstacle, is_static, is_lead_vehicle, is_occ) {
  maneuver_type_ = static_cast<ManeuverType>(maneuver_type);
  trajectory_ = trajectory;
  auto& trajectory_points = *trajectory_.mutable_trajectory_point();
  double cumulative_s = 0.0;
  if (trajectory_points.size() > 0) {
    trajectory_points[0].mutable_path_point()->set_s(0.0);
  }
  for (int i = 1; i < trajectory_points.size(); ++i) {
    const auto& prev = trajectory_points[i - 1];
    const auto& cur = trajectory_points[i];
    if (prev.relative_time() >= cur.relative_time()) {
      AERROR << "prediction time is not increasing."
             << "current point: " << cur.ShortDebugString()
             << "previous point: " << prev.ShortDebugString();
    }
    cumulative_s +=
        pnc::Distance(prev.path_point(), cur.path_point());
    trajectory_points[i].mutable_path_point()->set_s(cumulative_s);
  }
  if (is_lead_vehicle_ && trajectory_points.size() > 0 &&
      !FLAGS_enable_direct_use_v2v_acceleration) {
    acceleration_ = GetPointAtTime(0).a();
  }
}

pnc::TrajectoryPoint Obstacle::GetPointAtTime(
    const double relative_time) const {
  const auto& points = trajectory_.trajectory_point();
  if (points.size() < 2) {
    pnc::TrajectoryPoint point;
    point.mutable_path_point()->set_x(perception_obstacle_.position().x());
    point.mutable_path_point()->set_y(perception_obstacle_.position().y());
    point.mutable_path_point()->set_z(perception_obstacle_.position().z());
    point.mutable_path_point()->set_theta(perception_obstacle_.heading());
    point.mutable_path_point()->set_s(0.0);
    point.mutable_path_point()->set_kappa(0.0);
    point.mutable_path_point()->set_dkappa(0.0);
    point.mutable_path_point()->set_ddkappa(0.0);
    point.set_v(0.0);
    point.set_a(0.0);
    point.set_da(0.0);
    point.set_relative_time(0.0);
    return point;
  } else {
    auto comp = [](const pnc::TrajectoryPoint p, const double time) {
      return p.relative_time() < time;
    };

    auto it_lower =
        std::lower_bound(points.begin(), points.end(), relative_time, comp);

    if (it_lower == points.begin()) {
      return *points.begin();
    } else if (it_lower == points.end()) {
      return *points.rbegin();
    }
    return pnc::Interpolate(*(it_lower - 1), *it_lower, relative_time);
  }
}

pnc::Box2d Obstacle::GetBoundingBoxAtTime(const double t) const {
  pnc::TrajectoryPoint point = GetPointAtTime(t);
  return GetBoundingBox(point);
}

pnc::Box2d Obstacle::GetBoundingBoxAtS(const double s) const {
  const auto& points = trajectory_.trajectory_point();
  if (points.size() < 2) {
    return bounding_box_;
  }

  auto comp = [](const pnc::TrajectoryPoint& p, const double s) {
    return p.path_point().s() < s;
  };

  auto it_lower =
      std::lower_bound(points.begin(), points.end(), s, comp);

  if (it_lower == points.begin()) {
    return GetBoundingBox(points.begin()->path_point());
  } else if (it_lower == points.end()) {
    return GetBoundingBox(points.rbegin()->path_point());
  }
  pnc::PathPoint path_point =
      pnc::Interpolate((it_lower - 1)->path_point(),
                        it_lower->path_point(), s);
  return GetBoundingBox(path_point);
}

pnc::Box2d Obstacle::GetBoundingBox(
    const pnc::TrajectoryPoint& point) const {
  return pnc::Box2d({point.path_point().x(), point.path_point().y()},
                    point.path_point().theta(),
                    perception_obstacle_.length(),
                    perception_obstacle_.width());
}

pnc::Box2d Obstacle::GetBoundingBox(
    const pnc::PathPoint& point) const {
  return pnc::Box2d({point.x(), point.y()},
                    point.theta(),
                    perception_obstacle_.length(),
                    perception_obstacle_.width());
}

pnc::Polygon2d Obstacle::GetPolygon(const pnc::PathPoint& point) const {
  if (!polygon_.is_convex()) {
    return polygon_;
  }
  const double x0 = perception_obstacle_.position().x();
  const double y0 = perception_obstacle_.position().y();
  const double d_theta = point.theta() - perception_obstacle_.heading();
  const double cos_d = std::cos(d_theta);
  const double sin_d = std::sin(d_theta);
  std::vector<pnc::Vec2d> points;
  points.reserve(polygon_.corners().size());
  for (const auto& c : polygon_.corners()) {
    const double dx = c.x() - x0;
    const double dy = c.y() - y0;
    points.emplace_back(dx * cos_d - dy * sin_d + point.x(),
                        dx * sin_d + dy * cos_d + point.y());
  }
  return pnc::Polygon2d(points);
}

pnc::Polygon2d Obstacle::BuildConvexPolygon(
    const pnc::PerceptionObstacle& perception_obstacle) {
  if (perception_obstacle.polygon_point_size() < 3) {
    return pnc::Polygon2d();
  }
  std::vector<pnc::Vec2d> points;
  points.reserve(perception_obstacle.polygon_point_size());
  for (const auto& pt : perception_obstacle.polygon_point()) {
    points.emplace_back(pt.x(), pt.y());
  }
  pnc::Polygon2d polygon(points);
  if (!polygon.is_convex()) {
    AWARN << "obstacle " << perception_obstacle.id()
          << " polygon is not convex, use convex hull. points: "
          << perception_obstacle.polygon_point_size();
    if (!polygon.ComputeConvexHull()) {
      return pnc::Polygon2d();
    }
  }
  return polygon;
}

std::list<std::unique_ptr<Obstacle>> Obstacle::CreateObstacles(
    const pnc::PredictionObstacles& predictions) {
  std::list<std::unique_ptr<Obstacle>> obstacles;
  pnc::LocalizePose localize_pose = pnc::TruckStateProvider::localize_pose();

  ADEBUG << "prediction obstacle size: " << predictions.prediction_obstacle_size();

  pnc::LocalizePose from;
  pnc::LocalizePose to;
  from.x = predictions.localization_pose().x();
  from.y = predictions.localization_pose().y();
  from.heading = predictions.localization_pose().theta();
  to.x = localize_pose.x;
  to.y = localize_pose.y;
  to.heading = localize_pose.heading;
  int occ_count = 0;

  for (const auto& prediction_obstacle : predictions.prediction_obstacle()) {
    pnc::PredictionObstacle temp_prediction_obstacle;
    temp_prediction_obstacle.CopyFrom(prediction_obstacle);
    if (!IsValidPerceptionObstacle(temp_prediction_obstacle.perception_obstacle())) {
      // AERROR << "Invalid perception obstacle: "
      //        << temp_prediction_obstacle.perception_obstacle().DebugString();
      continue;
    }
    const auto perception_id =
        ObstacleId(temp_prediction_obstacle.perception_obstacle().id());

    pnc::PathPoint point;
    point.set_x(temp_prediction_obstacle.perception_obstacle().position().x());
    point.set_y(temp_prediction_obstacle.perception_obstacle().position().y());
    point.set_theta(temp_prediction_obstacle.perception_obstacle().heading());
    if (!FLAGS_use_utm_coordinate) {
      ADEBUG << "id: " << perception_id;
      ADEBUG << " trans before " << point.x() << " " << point.y() << " " << point.theta();
      pnc::PathPointPropagate(from, to, &point);
      ADEBUG << " trans after " << point.x() << " " << point.y() << " " << point.theta();
    }

    temp_prediction_obstacle.mutable_perception_obstacle()->mutable_position()->set_x(point.x()),
    temp_prediction_obstacle.mutable_perception_obstacle()->mutable_position()->set_y(point.y()),
    temp_prediction_obstacle.mutable_perception_obstacle()->set_heading(point.theta());

    auto* perception_obstacle =
        temp_prediction_obstacle.mutable_perception_obstacle();
    if (!FLAGS_use_utm_coordinate) {
      for (auto& pt : *perception_obstacle->mutable_polygon_point()) {
        double x = pt.x();
        double y = pt.y();
        pnc::PathPointPropagate(from, to, &x, &y);
        pt.set_x(x);
        pt.set_y(y);
      }
    }
    // 先判类型再整理多边形：凸包写回 polygon_point，无效就清空，构造时不再重复报 warn
    const bool is_occ = IsPolygonOnlyObstacle(*perception_obstacle);
    const pnc::Polygon2d polygon = BuildConvexPolygon(*perception_obstacle);
    perception_obstacle->clear_polygon_point();
    if (polygon.is_convex()) {
      for (const auto& c : polygon.corners()) {
        auto* pt = perception_obstacle->add_polygon_point();
        pt->set_x(c.x());
        pt->set_y(c.y());
      }
    }
    if (is_occ && !polygon.is_convex()) {
      AWARN << "polygon-only obstacle " << perception_id
            << " has no valid polygon, skip.";
      continue;
    }
    // 仅多边形目标按速度判静止，其余沿用上游
    const bool is_static =
        is_occ ? std::hypot(perception_obstacle->velocity().x(),
                            perception_obstacle->velocity().y()) <
                     kOccStaticSpeed
               : temp_prediction_obstacle.is_static();
    // 上游护栏这类目标 id 全是 -1：按帧内序号另起 id，也不算虚拟障碍物
    const std::string obstacle_id =
        is_occ ? "occ_" + std::to_string(occ_count++) : perception_id;
    auto add_obstacle = [&](Obstacle* const obstacle) {
      if (is_occ) {
        obstacle->is_virtual_ = false;
      } else {
        obstacle->use_polygon_geometry_ =
            FLAGS_use_polygon_for_sized_obstacle &&
            obstacle->polygon_.is_convex();
      }
      obstacles.emplace_back(obstacle);
    };

    if (temp_prediction_obstacle.prediction_trajectory().empty()) {
      add_obstacle(new Obstacle(obstacle_id, *perception_obstacle, is_static,
                                false, is_occ));
      continue;
    }

    int trajectory_index = 0;
    for (auto prediction_trajectory =
             temp_prediction_obstacle.mutable_prediction_trajectory()->begin();
         prediction_trajectory !=
         temp_prediction_obstacle.mutable_prediction_trajectory()->end();
         ++prediction_trajectory) {
      bool is_valid_trajectory = true;
      for (auto point = prediction_trajectory->mutable_trajectory()
                             ->mutable_trajectory_point()
                             ->begin();
           point != prediction_trajectory->mutable_trajectory()
                        ->mutable_trajectory_point()
                        ->end(); ++point) {
        if (!IsValidTrajectoryPoint(*point)) {
          AERROR << "obj:" << perception_id << " TrajectoryPoint: "
                 << prediction_trajectory->trajectory().ShortDebugString()
                 << " is NOT valid.";
          is_valid_trajectory = false;
          break;
        }
        if (!FLAGS_use_utm_coordinate) {
          pnc::PathPointPropagate(from, to, point->mutable_path_point());
        }
      }
      if (!is_valid_trajectory) {
        continue;
      }
      //TODO,imagine obstacle has one trajectory.
      AlignToPlanningTime(prediction_trajectory->trajectory(), is_static,
                          perception_obstacle);
      add_obstacle(new Obstacle(
          obstacle_id, *perception_obstacle,
          prediction_trajectory->trajectory(), is_static,
          prediction_trajectory->maneuver_type(), false, is_occ));
      ++trajectory_index;
    }
  }
  ADEBUG << "polygon-only obstacle size: " << occ_count;
  return obstacles;
}

void Obstacle::AlignToPlanningTime(const pnc::Trajectory& trajectory,
                                  const bool is_static,
                                  pnc::PerceptionObstacle* const obstacle) {
  constexpr double kMinMovingSpeed = 0.5;  // m/s
  constexpr double kZeroTimeTol = 1e-3;    // s
  if (!FLAGS_enable_obstacle_time_alignment || is_static ||
      obstacle->message_source() != 0 ||
      trajectory.trajectory_point().empty() ||
      std::hypot(obstacle->velocity().x(), obstacle->velocity().y()) <
          kMinMovingSpeed) {
    return;
  }
  // AlignPredictionTime 补出了 t=0 点才挪；首点不在 0 就是没对齐，保持原样
  const auto& p = trajectory.trajectory_point(0);
  if (std::fabs(p.relative_time()) > kZeroTimeTol) {
    return;
  }
  // Keep the polygon's position relative to its center unchanged during alignment.
  const double dx = p.path_point().x() - obstacle->position().x();
  const double dy = p.path_point().y() - obstacle->position().y();
  for (auto& point : *obstacle->mutable_polygon_point()) {
    point.set_x(point.x() + dx);
    point.set_y(point.y() + dy);
  }
  obstacle->mutable_position()->set_x(p.path_point().x());
  obstacle->mutable_position()->set_y(p.path_point().y());
}

std::unique_ptr<Obstacle> Obstacle::CreateObstacle(
    const std::string& id, 
    const double speed, const double acc,
    const pnc::Box2d& obstacle_box,
    const std::vector<pnc::TrajectoryPoint>& trajectory,
    const ManeuverType& maneuver_type,
    const bool is_lead_vehicle) {
  pnc::PerceptionObstacle perception_obstacle;
  // simulator needs a valid integer
  size_t negative_id = std::hash<std::string>{}(id);
  // set the first bit to 1 so negative_id became negative number
  negative_id |= (0x1 << 31);
  perception_obstacle.set_id(static_cast<int32_t>(negative_id));
  perception_obstacle.mutable_position()->set_x(obstacle_box.center().x());
  perception_obstacle.mutable_position()->set_y(obstacle_box.center().y());
  perception_obstacle.set_heading(obstacle_box.heading());
  perception_obstacle.mutable_velocity()->set_x(speed * std::cos(obstacle_box.heading()));
  perception_obstacle.mutable_velocity()->set_y(speed * std::sin(obstacle_box.heading()));
  perception_obstacle.mutable_acceleration()->set_x(acc * std::cos(obstacle_box.heading()));
  perception_obstacle.mutable_acceleration()->set_y(acc * std::sin(obstacle_box.heading()));
  perception_obstacle.set_length(obstacle_box.length());
  perception_obstacle.set_width(obstacle_box.width());
  perception_obstacle.set_height(0.0);
  perception_obstacle.set_type(
      pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE);

  std::vector<pnc::Vec2d> corner_points;
  obstacle_box.GetAllCorners(&corner_points);
  for (const auto& corner_point : corner_points) {
    auto* point = perception_obstacle.add_polygon_point();
    point->set_x(corner_point.x());
    point->set_y(corner_point.y());
  }

  pnc::Trajectory obs_trajectory;
  obs_trajectory.set_name("");
  for (const auto& pt : trajectory) {
    auto tem_pt = obs_trajectory.add_trajectory_point();
    *tem_pt = pt;
  }
  auto* obstacle =
      new Obstacle(
          id, perception_obstacle,
          obs_trajectory,
          false,
          maneuver_type,
          is_lead_vehicle);
  obstacle->is_virtual_ = false;
  return std::unique_ptr<Obstacle>(obstacle);
}

bool Obstacle::IsValidTrajectoryPoint(const pnc::TrajectoryPoint& point) {
  return !((!point.has_path_point()) || std::isnan(point.path_point().x()) ||
           std::isnan(point.path_point().y()) ||
           std::isnan(point.path_point().z()) ||
           std::isnan(point.path_point().theta()) ||
           std::isnan(point.v()) ||
           std::isnan(point.a()) ||
           std::isnan(point.da()) || std::isnan(point.relative_time()));
}

bool Obstacle::IsValidPerceptionObstacle(
    const pnc::PerceptionObstacle& obstacle) {
  if (obstacle.is_debug_obstacle() != 1) {
    ADEBUG << "invalid obstacle is_debug_obstacle:"
           << obstacle.is_debug_obstacle() << ", id: " << obstacle.id();
    return false;
  }
  if (obstacle.whole_ass_status() == 2) {
    ADEBUG << "invalid obstacle whole_ass_status:"
           << obstacle.whole_ass_status() << ", id: " << obstacle.id();
    return false;
  }
  // 仅多边形目标没有长宽高，这几项不查
  const bool is_polygon_only = IsPolygonOnlyObstacle(obstacle);
  if (!is_polygon_only && obstacle.length() <= 0.0) {
    AERROR << "invalid obstacle length:" << obstacle.length()
           << ", id: " << obstacle.id();
    return false;
  }
  if (!is_polygon_only && obstacle.width() <= 0.0) {
    AERROR << "invalid obstacle width:" << obstacle.width()
           << ", id: " << obstacle.id();
    return false;
  }
  if (!is_polygon_only && obstacle.height() <= 0.0) {
    AERROR << "invalid obstacle height:" << obstacle.height()
           << ", id: " << obstacle.id();
    return false;
  }
  if (obstacle.has_velocity()) {
    if (std::isnan(obstacle.velocity().x()) ||
        std::isnan(obstacle.velocity().y())) {
      AERROR << "invalid obstacle velocity:"
             << obstacle.velocity().DebugString() << ", id: " << obstacle.id();
      return false;
    }
    if (!is_polygon_only && obstacle.length() <= 1.0 &&
        obstacle.width() <= 1.0 &&
        std::hypot(obstacle.velocity().x(), obstacle.velocity().y()) > 10.0) {
      AERROR << "invalid obstacle velocity:"
             << obstacle.velocity().DebugString() << ", id: " << obstacle.id();
      return false;
    }
  }
  for (auto pt : obstacle.polygon_point()) {
    if (std::isnan(pt.x()) || std::isnan(pt.y())) {
      AERROR << "invalid obstacle polygon point:" << pt.DebugString()
             << ", id: " << obstacle.id();
      return false;
    }
  }
  return true;
}

bool Obstacle::IsPolygonOnlyObstacle(
    const pnc::PerceptionObstacle& obstacle) {
  return obstacle.length() <= 0.0 && obstacle.width() <= 0.0 &&
         obstacle.polygon_point_size() >= 3;
}

std::string Obstacle::ObstacleId(const int32_t perception_id) {
  constexpr int32_t kPlatoonIdBegin = 99990;
  constexpr int32_t kPlatoonIdEnd = 99999;
  constexpr int32_t kRenameOffset = 1000000;
  if (perception_id < kPlatoonIdBegin || perception_id > kPlatoonIdEnd) {
    return std::to_string(perception_id);
  }
  AWARN << "perception id " << perception_id
        << " collides with platoon vehicle id, renamed";
  return std::to_string(perception_id + kRenameOffset);
}

std::unique_ptr<Obstacle> Obstacle::CreateStaticVirtualObstacles(
    const std::string& id, const pnc::Box2d& obstacle_box) {
  // create a "virtual" perception_obstacle
  pnc::PerceptionObstacle perception_obstacle;
  // simulator needs a valid integer
  size_t negative_id = std::hash<std::string>{}(id);
  // set the first bit to 1 so negative_id became negative number
  negative_id |= (0x1 << 31);
  perception_obstacle.set_id(static_cast<int32_t>(negative_id));
  perception_obstacle.mutable_position()->set_x(obstacle_box.center().x());
  perception_obstacle.mutable_position()->set_y(obstacle_box.center().y());
  perception_obstacle.set_heading(obstacle_box.heading());
  perception_obstacle.mutable_velocity()->set_x(0);
  perception_obstacle.mutable_velocity()->set_y(0);
  perception_obstacle.set_length(obstacle_box.length());
  perception_obstacle.set_width(obstacle_box.width());
  perception_obstacle.set_height(1);
  perception_obstacle.set_type(
      pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE);

  std::vector<pnc::Vec2d> corner_points;
  obstacle_box.GetAllCorners(&corner_points);
  for (const auto& corner_point : corner_points) {
    auto* point = perception_obstacle.add_polygon_point();
    point->set_x(corner_point.x());
    point->set_y(corner_point.y());
  }
  auto* obstacle =
      new Obstacle(id, perception_obstacle, true);
  obstacle->is_virtual_ = true;
  return std::unique_ptr<Obstacle>(obstacle);
}


bool Obstacle::IsIgnore() const {
  return IsLongitudinalIgnore() && IsLateralIgnore();
}

bool Obstacle::IsLongitudinalIgnore() const {
  return longitudinal_decision_.has_ignore();
}

bool Obstacle::IsLateralIgnore() const {
  return lateral_decision_.has_ignore();
}

bool Obstacle::set_longitudinal_decision(const ObjectDecisionType& decision) {
  if (!IsLongitudinalDecision(decision)) {
    AERROR << decision.ShortDebugString() << " is not longitudinal.";
    return false;
  }
  longitudinal_decision_ = decision;
  return true;
}

bool Obstacle::set_lateral_decision(const ObjectDecisionType& decision) {
  if (!IsLateralDecision(decision)) {
    AERROR << decision.ShortDebugString() << " is not lateral.";
    return false;
  }
  lateral_decision_ = decision;
  return true;
}

bool Obstacle::IsLongitudinalDecision(const ObjectDecisionType& decision) {
  return decision.has_ignore() || decision.has_stop() || decision.has_overtake() ||
         decision.has_follow() || decision.has_yield();
}

bool Obstacle::IsLateralDecision(const ObjectDecisionType& decision) {
  return decision.has_ignore() || decision.has_nudge();
}

bool Obstacle::HasLongitudinalDecision() const {
  return longitudinal_decision_.object_tag_case() !=
      ObjectDecisionType::OBJECT_TAG_NOT_SET;
}

bool Obstacle::HasLateralDecision() const {
  return lateral_decision_.object_tag_case() !=
      ObjectDecisionType::OBJECT_TAG_NOT_SET;
}

std::string Obstacle::DebugString() const {
  std::stringstream ss;
  ss << "TODO: add debug content";
  return ss.str();
}

} // namespace planning
} // namespace deepway
