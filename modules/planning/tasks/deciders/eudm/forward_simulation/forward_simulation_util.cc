/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ForwardSimulation 的通用工具，从 forward_simulation.cc 拆分而来： 1) 命名空间级几何判定自由函数（FrontDistanceAlongHeading、
// IsObstacleAheadOfEgoRear、IsObstacleInFront、IsObstacleAhead、BoxOverlapPolygon）。
// 这些函数的声明在 forward_simulation.h，被 safety_checker、 lane_follow_key_scenarios、forward_simulation_gap 及主文件多处使用，
// 这里只是把定义集中到本文件。
// 2) 无状态小工具成员函数（PredictionXYAt、FindEgoLaneId、IsLatLonSequence、 GetTargetRefLine、WheelBaseEstimation），声明仍在
// forward_simulation.h。
// 3) 文件末尾集中放置了三个当前无调用点的死代码成员函数 （FindLeadVehicleLaneId、IsObstacleOnLane、FindObstacleProjectionInfo），带 "死代码（TODO:
// 待清理）" 标记区块，清理步骤见该处注释。

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/math/box2d.h"
#include "common/util/coordinate.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {
// Compute the minimum distance from the front two corners of box1 to the edges of box2, measured along box1's
// heading direction. For each front corner of box1, a ray is cast along box1's heading;
// the intersection of each ray with each edge of box2 is computed, and the minimum distance (t >= 0) is returned.
// Also computes the distance from box2's corners to box1's front edge so that even when the ray misses, a
// meaningful distance is returned. Returns +infinity if no intersection is found.
double FrontDistanceAlongHeading(const pnc::Box2d& box1, const pnc::Box2d& box2) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));

  // Front two corners of box1: indices 0 (front-right) and 3 (front-left)
  const auto& corners1 = box1.corners();
  const pnc::Vec2d front_corners[2] = {corners1[0], corners1[3]};

  // All four corners of box2
  const auto& corners2 = box2.corners();

  double min_dist = std::numeric_limits<double>::infinity();

  for (const auto& corner : front_corners) {
    for (size_t i = 0; i < 4; ++i) {
      const pnc::Vec2d& A = corners2[i];
      const pnc::Vec2d& B = corners2[(i + 1) % 4];
      const pnc::Vec2d e = B - A;  // edge vector
      const pnc::Vec2d w = A - corner;  // vector from corner to edge start

      // Solve: corner + t * dir = A + s * e  (t >= 0, s in [0, 1])
      // Using Cramer's rule:
      // t = cross(e, w) / cross(e, dir)
      // s = cross(dir, w) / cross(e, dir)
      const double cross_e_dir = e.x() * dir.y() - e.y() * dir.x();
      if (std::abs(cross_e_dir) < pnc::kMathEpsilon) continue;  // ray and edge are parallel, skip

      const double cross_e_w = e.x() * w.y() - e.y() * w.x();
      const double cross_dir_w = dir.x() * w.y() - dir.y() * w.x();

      const double t = cross_e_w / cross_e_dir;
      const double s = cross_dir_w / cross_e_dir;

      if (t >= 0.0 && s >= 0.0 && s <= 1.0) { min_dist = std::min(min_dist, t); }
    }
  }

  // Also compute the distance from box2's corners to box1's front edge (the edge between corners[0] and
  // corners[3]), so that even when the ray from box1's front corners misses box2, we still get a meaningful
  // distance from the other direction.
  const pnc::Vec2d front_edge = corners1[3] - corners1[0];  // front edge vector
  const double front_edge_len = front_edge.Length();
  const pnc::Vec2d lat_dir = pnc::Vec2d(-dir.y(), dir.x());  // lateral dir
  const double half_width = front_edge_len * 0.5;
  const pnc::Vec2d front_mid = (corners1[0] + corners1[3]) * 0.5;
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - front_mid;
    const double t = v.x() * dir.x() + v.y() * dir.y();
    if (t >= 0.0) { min_dist = std::min(min_dist, t); }
  }

  return min_dist;
}

// Check if the obstacle's initial bounding box has at least one corner that projects at least min_dist ahead of
// the ego's rear edge in the ego's heading direction.
// Used to determine whether the ego should be treated as the obstacle's leading vehicle.
bool IsObstacleAheadOfEgoRear(const pnc::Box2d& obst_init_box, const pnc::Box2d& ego_init_box, double min_dist) {
  const pnc::Vec2d ego_center = ego_init_box.center();
  const double ego_heading = ego_init_box.heading();
  const double ego_half_length = ego_init_box.length() * 0.5;
  const pnc::Vec2d ego_dir(std::cos(ego_heading), std::sin(ego_heading));
  for (const auto& corner : obst_init_box.corners()) {
    const pnc::Vec2d rel = corner - ego_center;
    const double proj = rel.x() * ego_dir.x() + rel.y() * ego_dir.y();
    if (proj > -ego_half_length + min_dist) return true;
  }
  return false;
}

// Check if box2 is directly in front of box1 along box1's heading direction.
// Checks both lateral and longitudinal conditions:
// 1. Lateral: the minimum absolute lateral projection of box2's corners
// onto the axis perpendicular to box1's heading is less than half of
// box1's width + tolerance (box2 is within box1's lateral extent).
// 2. Longitudinal: the maximum forward projection of box2's corners onto
// box1's heading direction is positive (at least part of box2 is ahead of box1's center).
bool IsObstacleInFront(const pnc::Box2d& box1, const pnc::Box2d& box2, double tolerance) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));
  const pnc::Vec2d lat_dir(-std::sin(heading), std::cos(heading));
  const pnc::Vec2d center = box1.center();
  const double half_width = box1.width() * 0.5;
  const double half_length = box1.length() * 0.5;
  const auto& corners2 = box2.corners();

  double min_lat = std::numeric_limits<double>::infinity();
  double max_lon = -std::numeric_limits<double>::infinity();
  double max_lat_signed = -std::numeric_limits<double>::infinity();
  double min_lat_signed = std::numeric_limits<double>::infinity();
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - center;
    const double lat_signed = v.x() * lat_dir.x() + v.y() * lat_dir.y();
    const double lat = std::fabs(lat_signed);
    const double lon = v.x() * dir.x() + v.y() * dir.y();
    min_lat = std::min(min_lat, lat);
    max_lon = std::max(max_lon, lon);
    max_lat_signed = std::max(max_lat_signed, lat_signed);
    min_lat_signed = std::min(min_lat_signed, lat_signed);
  }

  bool lateral_overlap = min_lat < half_width + tolerance;
  // Straddle check: corners on both sides beyond half_width → overlap.
  if (!lateral_overlap && max_lat_signed > half_width && min_lat_signed < -half_width) { lateral_overlap = true; }

  return lateral_overlap && max_lon > half_length;
}

// Check if box2 is longitudinally ahead of box1 along box1's heading direction, ignoring lateral position.
bool IsObstacleAhead(const pnc::Box2d& box1, const pnc::Box2d& box2) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));
  const pnc::Vec2d center = box1.center();
  const double half_length = box1.length() * 0.5;

  const auto& corners2 = box2.corners();

  double max_lon = -std::numeric_limits<double>::infinity();
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - center;
    const double lon = v.x() * dir.x() + v.y() * dir.y();
    max_lon = std::max(max_lon, lon);
  }

  return max_lon > half_length;
}

// 两 box 相交多边形（Sutherland-Hodgman：a 的角点多边形被 b 的四条边
// 半平面逐次裁剪，输出顶点序列）。退化（顶点 <3，即无有效交叠）返回 false。
bool BoxOverlapPolygon(const pnc::Box2d& a, const pnc::Box2d& b,
                       std::vector<pnc::Vec2d>* out_poly) {
  std::vector<pnc::Vec2d> poly;
  a.GetAllCorners(&poly);
  std::vector<pnc::Vec2d> clip;
  b.GetAllCorners(&clip);
  const pnc::Vec2d bc = b.center();
  for (size_t i = 0; i < clip.size(); ++i) {
    const pnc::Vec2d& p1 = clip[i];
    const pnc::Vec2d& p2 = clip[(i + 1) % clip.size()];
    const double ex = p2.x() - p1.x();
    const double ey = p2.y() - p1.y();
    // 以内侧参考（b 质心）定方向，避免依赖角点缠绕顺序
    const double refc = ex * (bc.y() - p1.y()) - ey * (bc.x() - p1.x());
    const auto side = [&](const pnc::Vec2d& q) {
      return ex * (q.y() - p1.y()) - ey * (q.x() - p1.x());
    };
    std::vector<pnc::Vec2d> src;
    src.swap(poly);
    if (src.empty()) return false;
    for (size_t k = 0; k < src.size(); ++k) {
      const pnc::Vec2d& cur = src[k];
      const pnc::Vec2d& prev = src[(k + src.size() - 1) % src.size()];
      const double sc = side(cur);
      const double sp = side(prev);
      const bool cur_in = sc * refc >= 0.0;
      const bool prev_in = sp * refc >= 0.0;
      if (cur_in) {
        if (!prev_in) {
          const double t = sp / (sp - sc);
          poly.push_back(prev + (cur - prev) * t);
        }
        poly.push_back(cur);
      } else if (prev_in) {
        const double t = sp / (sp - sc);
        poly.push_back(prev + (cur - prev) * t);
      }
    }
  }
  if (poly.size() < 3) return false;
  out_poly->swap(poly);
  return true;
}

bool ForwardSimulation::PredictionXYAt(const std::vector<CandidateTrajectoryPoint>& traj, const double t,
                                       double* const x, double* const y) {
  if (traj.empty() || t < traj.front().relative_time() || t > traj.back().relative_time()) return false;
  size_t hi = 1;
  while (hi < traj.size() && traj[hi].relative_time() < t) { ++hi; }
  if (hi >= traj.size()) {
    *x = traj.back().path_point().x();
    *y = traj.back().path_point().y();
    return true;
  }
  const auto& p0 = traj[hi - 1];
  const auto& p1 = traj[hi];
  const double span = p1.relative_time() - p0.relative_time();
  const double r = span > 1e-6 ? (t - p0.relative_time()) / span : 0.0;
  *x = p0.path_point().x() + r * (p1.path_point().x() - p0.path_point().x());
  *y = p0.path_point().y() + r * (p1.path_point().y() - p0.path_point().y());
  return true;
}

std::string ForwardSimulation::FindEgoLaneId(Frame* const frame, const pnc::Vec2d& ego_xy) {
  std::string platoon_lane_id;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) { platoon_lane_id = platoon_ref_line->reference_line().id(); }
  std::shared_ptr<ReferenceLineInfo> ego_ref_line;
  double min_dis = std::numeric_limits<double>::infinity();
  pnc::SLPoint ego_sl;
  for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
    if (ref_line_info->reference_line().id() == platoon_lane_id) continue;
    if (!ref_line_info->reference_line().XYToSL(ego_xy, &ego_sl)) continue;
    if (std::fabs(ego_sl.l()) > 2.7) continue;
    if (std::fabs(ego_sl.l()) < min_dis) {
      min_dis = std::fabs(ego_sl.l());
      ego_ref_line = ref_line_info;
    }
  }
  return ego_ref_line ? ego_ref_line->reference_line().id() : "";
}

bool ForwardSimulation::IsLatLonSequence(const ActionSequence& action_sequence, EudmLatAction lat_action, EudmLonAction lon_action) {
  const int num_actions = action_sequence.dcp_actions_size();
  if (num_actions < 2) return false;
  // Layer 0 is the ongoing action; layers 1..N-1 define the sequence.
  for (int i = 1; i < num_actions; ++i) {
    const auto& action = action_sequence.dcp_actions(i);
    if (action.lat_action() != lat_action || action.lon_action() != lon_action) return false;
  }
  return true;
}

const std::shared_ptr<ReferenceLineInfo> ForwardSimulation::GetTargetRefLine(const DcpAction& action, Frame* const frame) {
  if (action.lat_action() == EudmLatAction::LANE_KEEPING) {
    auto ref_line = frame->GetCurrentReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT) {
    auto ref_line = frame->GetLeftReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
    auto ref_line = frame->GetRightReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    auto ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  }
  return nullptr;
}

double ForwardSimulation::WheelBaseEstimation(double length) {
  constexpr double kWheelBaseRatio = 0.6;
  constexpr double kMaxWheelBase = 6.0;
  return std::min(length * kWheelBaseRatio, kMaxWheelBase);
}

// ==================== 死代码（TODO: 待清理）====================
// 以下 3 个成员函数经全模块 grep 确认零调用者，仅保留实现以维持链接。
// 清理方法：删除本区块的全部函数定义，并同步删除 forward_simulation.h 中 FindLeadVehicleLaneId / IsObstacleOnLane /
// FindObstacleProjectionInfo 的声明 （以及不再被引用的 shifted_path_ 成员，forward_simulation.h 与 forward_simulation.cc 中的定义）。
// 删除后无需改动其它代码。

std::string ForwardSimulation::FindLeadVehicleLaneId() {
  if (!LeadVehicle::Instance()->is_valided()) return "";
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == lead_id && !obs.is_ego) return kv.first;
    }
  }
  return "";
}

bool ForwardSimulation::IsObstacleOnLane(const std::string& lane_id, const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) return true;
  }
  return false;
}

ProjectInfo ForwardSimulation::FindObstacleProjectionInfo(const std::string& lane_id, const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) return pi;
  }
  ProjectInfo project_info;
  return project_info;
}
}  // namespace planning
}  // namespace deepway
