/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"

#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"
#include "pnc_map/discrete_points_math.h"
#include "common/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "pnc_map/data_pool.h"
#include "common/file/file.h"
#include "common/time/time.h"
#include "common/alarm/alarm.h"
#include "common/gflags/global_gflags.h"
#include "platoon/lead_vehicle.h"

#ifndef ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
#define ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG 0
#endif

namespace deepway {
namespace planning {

namespace {
constexpr double kTollGateAvmForwardRange = 12.0;
constexpr double kTollGateAvmLateralRange = 6.0;
// 找道路边界的最远距离，再远就当这一侧没有边界。
constexpr double kRoadEdgeSearchRange = 20.0;
// 边界点比上一段往回走超过这么多就当折返丢掉；拐角、横穿车道的连接段不往回走。
constexpr double kRoadEdgeFoldBackTolerance = 1.0;
}  // namespace

using deepway::pnc::RestrictedLaneType;
using deepway::pnc::LaneMarkingType;

bool ReferenceLineProvider::Start() { 
  pnc::File::GetProtoConfig<PncMapConfig>(
      FLAGS_pnc_map_config_file, &config_);
  AINFO << "pnc map config: ";
  AINFO << config_.DebugString();
  topology_cognition_.Init(config_.topology_cognition_config());
  PurePursuitController::Instance()->Init(config_.pp_config());
  return true;
}

bool ReferenceLineProvider::CreateReferenceLines(
    const std::shared_ptr<pnc::Routing>& routing,
    const std::shared_ptr<pnc::EmLanes>& em_lanes,
    std::list<ReferenceLine>* const reference_lines) {
  double start = pnc::Time::NowInSeconds();  

  if (reference_lines == nullptr) {
    AERROR << "reference_lines is nullptr!";
    return false;
  }
  reference_lines->clear();

  if (em_lanes == nullptr) {
    AERROR << "em_lanes is nullptr!";
    return false;
  }

  // 边界每帧重建，em_lanes 过期时也不沿用上一帧的。
  left_road_boudary_.clear();
  right_road_boudary_.clear();
  left_road_boudary_types_.clear();
  right_road_boudary_types_.clear();
  
  std::shared_ptr<const TollGateAvmRoadBoundaryData>
      toll_gate_avm_boundary_data;
  if (std::fabs(start - em_lanes->header().timestamp_sec()) <
          FLAGS_emlanes_msg_delay_threshold) {
    em_localize_.x = em_lanes->em_pose().x();
    em_localize_.y = em_lanes->em_pose().y();
    em_localize_.heading = em_lanes->em_pose().theta();
    pnc_localize_ = pnc::TruckStateProvider::localize_pose();

    // 位姿修正要用本帧位姿，所以放在位姿更新之后。
    // 自车车道线有一根 quality 为 0 时，左右道路边界都不用。
    if (IsEgoLaneMarkingInvalid(*em_lanes)) {
      AINFO << "Ego lane marking quality invalid, ignore road boundary.";
    } else {
      ConstrucRoadBoundary(em_lanes->left_road_boudary(),
                           em_lanes->left_road_boundary_types(),
                           em_lanes->right_road_boudary(),
                           em_lanes->right_road_boundary_types());
    }

    origin_ = Vec2d(pnc::TruckStateProvider::tractor_x(),
                    pnc::TruckStateProvider::tractor_y());
    toll_gate_avm_boundary_data =
        BuildTollGateAvmRoadBoundaryData(*em_lanes);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate AVM boundary data prepared for reference lines: "
           << "lane_count=" << em_lanes->lane_info_size()
           << ", left_points="
           << (toll_gate_avm_boundary_data == nullptr
                   ? 0U
                   : toll_gate_avm_boundary_data->left_boundary.size())
           << ", right_points="
           << (toll_gate_avm_boundary_data == nullptr
                   ? 0U
                   : toll_gate_avm_boundary_data->right_boundary.size());
#endif
    
    for (const auto& lane_info : em_lanes->lane_info()) {
      ReferenceLine reference_line;

      // get lane id
      int lane_id = lane_info.lane_id();
      int left_lane_mark_id = lane_info.leftline_id();
      int right_lane_mark_id = lane_info.rightline_id();

      bool is_right_turn_lane = IsRightTurnLane(lane_info);
      bool is_u_turn_lane = IsUTurnLane(lane_info);

      // get side lane marks
      if (!GetLaneMarkbyId(left_lane_mark_id, em_lanes->lane_mark(), &left_lane_mark_)) {
        AERROR << "Lane " << lane_id << " get left lanemark failed.";
        continue;
      }

      if (!GetLaneMarkbyId(right_lane_mark_id, em_lanes->lane_mark(), &right_lane_mark_)) {
        AERROR << "Lane " << lane_id << " get right lanemark failed.";
        continue;
      }

      std::vector<PathPoint> path_points;
      if (!ConstructPathPoints(lane_info.pts_center(), &path_points)) {
        AERROR << "Construct path points failed.";
        continue;
      }

      if (config_.enable_pose_correction() && !FLAGS_use_utm_coordinate) {
        TransformCoordinate(&path_points);
      }

      if (config_.enable_smooth()) {
        bool status = false;
        status = SmoothRefrenceLine(is_right_turn_lane, is_u_turn_lane, &path_points);
        if (!status) {
          AERROR << "PolynomialCurve Reference Line smoother failed.";
          continue;
        }
        
        if (config_.pp_config().enable()) {
          FLAGS_enable_restrict_kappa_path_optimization = false;
          status = PurePursuitController::Instance()->Track(&path_points);
        } else {
          FLAGS_enable_restrict_kappa_path_optimization = true;
        }
        
        if (!status) {
          AERROR << "PP smoother failed.";
          continue;
        }
      }
      reference_line.set_path_points(path_points);

      SetLaneProperties(routing, lane_info, em_lanes->lane_info(),
                        &reference_line);
      reference_line.SetTollGateAvmRoadBoundary(
          toll_gate_avm_boundary_data);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Toll-gate AVM boundary data attached: lane_id=" << lane_id
             << ", reference_line_id=" << reference_line.id()
             << ", left_points="
             << (toll_gate_avm_boundary_data == nullptr
                     ? 0U
                     : toll_gate_avm_boundary_data->left_boundary.size())
             << ", right_points="
             << (toll_gate_avm_boundary_data == nullptr
                     ? 0U
                     : toll_gate_avm_boundary_data->right_boundary.size());
#endif

      reference_lines->emplace_back(reference_line);
    }
    ADEBUG << "reference_line size: " << reference_lines->size();
  }

  if (reference_lines->empty()) {
    Alarm::Instance()->AddErrorType(ErrorType::kReferenceLineEmpty);
  } else if (reference_lines->size() != em_lanes->lane_info_size()) {
    Alarm::Instance()->AddErrorType(ErrorType::kHasReferenceLineFailed);
  }

  topology_cognition_.Process(*reference_lines);

  time_delay_ms_ = (pnc::Time::NowInSeconds() - start) * 1000.0;
  ADEBUG << "Cost Time of Reference Line Provider is: " << time_delay_ms_ << "ms";

  if (LeadVehicle::Instance()->is_valided()) {
    if (!LeadVehicle::Instance()->GenerateReferenceLine(reference_lines)) {
      AERROR << "Failed to generate Lead Vehicle Reference Line!";
    } else if (!reference_lines->empty() &&
               reference_lines->back().id() == "9999") {
      // Always replace the output reference line's data, including nullptr:
      // unavailable current-frame AVM must not inherit an old observation.
      reference_lines->back().SetTollGateAvmRoadBoundary(
          toll_gate_avm_boundary_data);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Toll-gate AVM boundary data attached: reference_line_id=9999"
             << ", left_points="
             << (toll_gate_avm_boundary_data == nullptr
                     ? 0U
                     : toll_gate_avm_boundary_data->left_boundary.size())
             << ", right_points="
             << (toll_gate_avm_boundary_data == nullptr
                     ? 0U
                     : toll_gate_avm_boundary_data->right_boundary.size());
#endif
    }
  }

  // 真实道路边界等 9999 生成后一起算，9999 也要用。
  const auto boundary_geometry = BuildRoadBoundaryGeometry();
  for (auto& reference_line : *reference_lines) {
    CalculateRoadBoundary(&reference_line);
    reference_line.SetRoadBoundaryGeometry(boundary_geometry);
  }

  ADEBUG << "reference_line size: " << reference_lines->size();
  
  // Set Debug Infos
  DataPool::Instance()->set_reference_lines(*reference_lines);
  DataPool::Instance()->push_em_lanes(em_lanes);
  return true;
}

bool ReferenceLineProvider::GetLaneMarkbyId(
    const int id, 
    const google::protobuf::RepeatedPtrField<LaneMark>& lane_marks,
    LaneMark* const target_lane_mark) {
  bool res = false;
  for (const auto& lane_mark : lane_marks) {
    if (lane_mark.id() == id) {
      *target_lane_mark = lane_mark;
      res = true;
      break;
    }
  }
  return res;
}

void ReferenceLineProvider::GetAdjacentLaneIdByOrder(
    const LaneOrder& lane_order,
    const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
    std::string* const left_lane_id,
    std::string* const right_lane_id) {
  auto left_lane = std::find_if(lane_infos.begin(), lane_infos.end(),
                       [&](const LaneInfo& lane_info) {
                         return lane_info.lane_order() == lane_order + 1;
                       });
  if (left_lane == lane_infos.end()) {
    *left_lane_id = "";
  } else {
    *left_lane_id = std::to_string(left_lane->lane_id());
  }

  auto right_lane = std::find_if(lane_infos.begin(), lane_infos.end(),
                      [&](const LaneInfo& lane_info) {
                        return lane_info.lane_order() == lane_order - 1;
                      });
  if (right_lane == lane_infos.end()) {
    *right_lane_id = "";
  } else {
    *right_lane_id = std::to_string(right_lane->lane_id());
  }
}

void ReferenceLineProvider::GetRoadWidth(
    const LaneOrder& lane_order, 
    const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
    double* const left_road_width,
    double* const right_road_width) {
  
  *left_road_width = 0.0;
  *right_road_width = 0.0;
  for (const auto& lane_info : lane_infos) {
    if (lane_order > lane_info.lane_order()) { // right
      *right_road_width += lane_info.width();
    } else if (lane_order < lane_info.lane_order()) { // left
      *left_road_width += lane_info.width();
    } else { // current
      *left_road_width += 0.5 * lane_info.width();
      *right_road_width += 0.5 * lane_info.width();
    }
  }
}

bool ReferenceLineProvider::ConstructPathPoints(
    const google::protobuf::RepeatedPtrField<Point3D>& line,
    std::vector<PathPoint>* const path_points) {
  if (!path_points) {
    AERROR << "Input ptr is Null.";
    return false;
  }

  constexpr double kMinPointGap = 1e-3;
  int num = line.size();
  std::vector<std::pair<double, double>> xy_points;
  xy_points.reserve(num);
  for (int i = 0; i < num; ++i) {
    if (!xy_points.empty() &&
        std::hypot(line[i].x() - xy_points.back().first,
                   line[i].y() - xy_points.back().second) < kMinPointGap) {
      continue;
    }
    xy_points.emplace_back(line[i].x(), line[i].y());
  }

  if (!DiscretePointsMath::ComputePathProfile(xy_points, path_points)) {
    return false;
  }

  TrimPathPoints(path_points);
  return true;
}

void ReferenceLineProvider::TransformCoordinate(
    std::vector<PathPoint>* const path_points) {

  double x_diff_map = pnc_localize_.x - em_localize_.x;
  double y_diff_map = pnc_localize_.y - em_localize_.y;

  double cos_map_veh = std::cos(em_localize_.heading);
  double sin_map_veh = std::sin(em_localize_.heading);

  double x_diff_veh = cos_map_veh * x_diff_map + sin_map_veh * y_diff_map;
  double y_diff_veh = -sin_map_veh * x_diff_map + cos_map_veh * y_diff_map;

  double heading_diff = pnc_localize_.heading - em_localize_.heading;

  double cos_theta = std::cos(heading_diff);
  double sin_theta = -std::sin(heading_diff);

  double tx = -(cos_theta * x_diff_veh - sin_theta * y_diff_veh);
  double ty = -(sin_theta * x_diff_veh + cos_theta * y_diff_veh);

  std::for_each(path_points->begin(), path_points->end(),
                [&cos_theta, &sin_theta, &tx, &ty, &heading_diff]
                (PathPoint& pt) {
                  double x = pt.x();
                  double y = pt.y();
                  double theta = pt.theta();

                  double x_new = cos_theta * x - sin_theta * y + tx;
                  double y_new = sin_theta * x + cos_theta * y + ty;
                  double theta_new = pnc::NormalizeAngle(theta - heading_diff);

                  pt.set_x(x_new);
                  pt.set_y(y_new);
                  pt.set_theta(theta_new);
                });
}

void ReferenceLineProvider::TransformCoordinate(
    std::vector<Point2D>* const points) {
  double x_diff_map = pnc_localize_.x - em_localize_.x;
  double y_diff_map = pnc_localize_.y - em_localize_.y;

  double cos_map_veh = std::cos(em_localize_.heading);
  double sin_map_veh = std::sin(em_localize_.heading);

  double x_diff_veh = cos_map_veh * x_diff_map + sin_map_veh * y_diff_map;
  double y_diff_veh = -sin_map_veh * x_diff_map + cos_map_veh * y_diff_map;

  double heading_diff = pnc_localize_.heading - em_localize_.heading;

  double cos_theta = std::cos(heading_diff);
  double sin_theta = -std::sin(heading_diff);

  double tx = -(cos_theta * x_diff_veh - sin_theta * y_diff_veh);
  double ty = -(sin_theta * x_diff_veh + cos_theta * y_diff_veh);

  std::for_each(points->begin(), points->end(),
                [&cos_theta, &sin_theta, &tx, &ty]
                (Point2D& pt) {
                  double x = pt.x();
                  double y = pt.y();

                  double x_new = cos_theta * x - sin_theta * y + tx;
                  double y_new = sin_theta * x + cos_theta * y + ty;

                  pt.set_x(x_new);
                  pt.set_y(y_new);
                });
}

void ReferenceLineProvider::TransformCoordinate(
    google::protobuf::RepeatedPtrField<Point2D>* const points) {
  double x_diff_map = pnc_localize_.x - em_localize_.x;
  double y_diff_map = pnc_localize_.y - em_localize_.y;

  double cos_map_veh = std::cos(em_localize_.heading);
  double sin_map_veh = std::sin(em_localize_.heading);

  double x_diff_veh = cos_map_veh * x_diff_map + sin_map_veh * y_diff_map;
  double y_diff_veh = -sin_map_veh * x_diff_map + cos_map_veh * y_diff_map;

  double heading_diff = pnc_localize_.heading - em_localize_.heading;

  double cos_theta = std::cos(heading_diff);
  double sin_theta = -std::sin(heading_diff);

  double tx = -(cos_theta * x_diff_veh - sin_theta * y_diff_veh);
  double ty = -(sin_theta * x_diff_veh + cos_theta * y_diff_veh);

  std::for_each(points->begin(), points->end(),
                [&cos_theta, &sin_theta, &tx, &ty]
                (Point2D& pt) {
                  double x = pt.x();
                  double y = pt.y();

                  double x_new = cos_theta * x - sin_theta * y + tx;
                  double y_new = sin_theta * x + cos_theta * y + ty;

                  pt.set_x(x_new);
                  pt.set_y(y_new);
                });
}

void ReferenceLineProvider::TrimPathPoints(
    std::vector<PathPoint>* const path_points) {
  
  std::vector<PathPoint>::iterator ego_iter, back_trimed_iter, forward_trimed_iter;
  ego_iter = path_points->begin();
  double min_dis = std::numeric_limits<double>::infinity();
  bool find_ego_iter = false;
  for (auto iter = path_points->begin(); iter != path_points->end(); ++iter) {
    double dis = std::hypot(iter->x() - origin_.x(), iter->y() - origin_.y());
    if (std::fabs(pnc::NormalizeAngle(iter->theta() - pnc::TruckStateProvider::tractor_heading())) < M_PI / 3.0 && 
        dis < min_dis) {
      min_dis = dis;
      ego_iter = iter;
      find_ego_iter = true;
    }
  }

  if (!find_ego_iter) {
    return;
  }

  if (std::hypot(ego_iter->x() - origin_.x(), ego_iter->y() - origin_.y()) > 10.0) {
    return;
  }

  for (back_trimed_iter = ego_iter; back_trimed_iter != path_points->begin(); 
       --back_trimed_iter) {
    if (ego_iter->s() - back_trimed_iter->s() > config_.look_backward_distance()) {
        break;
    }
  }

  constexpr double kEmlanesError = 10.0;
  if (ego_iter->s() - back_trimed_iter->s() > 
          config_.look_backward_distance() + kEmlanesError) {
    ++back_trimed_iter;
  }

  double forward_distance = pnc::TruckStateProvider::speed() * 
      config_.look_forward_time_sec();

  forward_distance = forward_distance > config_.look_forward_short_distance()
      ? config_.look_forward_long_distance()
      : config_.look_forward_short_distance();

  for (forward_trimed_iter = ego_iter; forward_trimed_iter != path_points->end(); 
       ++forward_trimed_iter) {
    if (forward_trimed_iter->s() - ego_iter->s() > forward_distance) {
      break;
    }
  }

  *path_points = std::vector<PathPoint>(back_trimed_iter, forward_trimed_iter);

  // update s
  double s = path_points->front().s();
  for (auto& pt : *path_points) {
    pt.set_s(pt.s() - s);
  }
}

bool ReferenceLineProvider::SmoothRefrenceLine(
    const bool is_right_turn_lane,
    const bool is_u_turn_lane,
    std::vector<PathPoint>* const path_points) {
  if (!path_points || path_points->size() < 2) {
    AERROR << "Origin reference line ptr is null or size < 2.";
    return false;
  }

  std::vector<double> s_vec, x_vec, y_vec;
  SmoothPointsSample(
      *path_points, 
      is_right_turn_lane, 
      is_u_turn_lane, 
      &s_vec, &x_vec, &y_vec);

  Eigen::Map<Eigen::VectorXd> s_data(s_vec.data(), s_vec.size());
  Eigen::Map<Eigen::VectorXd> x_data(x_vec.data(), x_vec.size());
  Eigen::Map<Eigen::VectorXd> y_data(y_vec.data(), y_vec.size());

  double weight_position = config_.weight_position();
  if (is_right_turn_lane || is_u_turn_lane) {
    weight_position *= config_.weight_position_ratio();;
  }

  if (pnc::TruckStateProvider::speed() > 62.0 / 3.6 &&
      !is_right_turn_lane && !is_u_turn_lane) {
    weight_position = 0.0001;
  }

  pnc::CubicSplineSmoother spline_xs, spline_ys;
  if (!spline_xs.Init(s_data, x_data, weight_position) ||
      !spline_ys.Init(s_data, y_data, weight_position)) {
    AERROR << "Reference line spline init failed.";
    return false;
  }

  std::vector<PathPoint> smoothed_path_points;
  pnc::PathPoint path_point;
  double s_max = s_vec.back();
  if (config_.pp_config().enable()) {
    s_max += config_.pp_config().lookahead_distance();
  }
  for (double s = s_vec.front(); s <= s_max; s += config_.resolution()) {
    ConstructPointFromSpline(s, &spline_xs, &spline_ys, &path_point);
    smoothed_path_points.push_back(path_point);
  }

  *path_points = smoothed_path_points;
  return true;
}

void ReferenceLineProvider::SmoothPointsSample(
    const std::vector<PathPoint>& path_points,
    const bool is_right_turn_lane,
    const bool is_u_turn_lane,
    std::vector<double>* const s_vec,
    std::vector<double>* const x_vec,
    std::vector<double>* const y_vec) {
  s_vec->clear();
  x_vec->clear();
  y_vec->clear();

  constexpr double kSplineOrder = 3;
  double config_spline_length = config_.spline_length();
  if (pnc::TruckStateProvider::speed() > 62.0 / 3.6 &&
      !is_right_turn_lane && !is_u_turn_lane &&
      config_spline_length < 15.0) {
      config_spline_length = 25.0;
  }
  const double spline_length = std::fmin(
      (path_points.back().s() - path_points.front().s()) / kSplineOrder, 
      config_spline_length);
  
  int num = static_cast<int>(path_points.size());
  double s = 0.0;
  for (int i = 0; i < num; ++i) {
    if (i == 0) {
      s_vec->push_back(path_points.at(i).s());
      x_vec->push_back(path_points.at(i).x() - origin_.x()); 
      y_vec->push_back(path_points.at(i).y() - origin_.y());
    } else if (i == num - 1 && num > 1) {
      s += std::hypot(path_points.at(i).x() - x_vec->back(),
                      path_points.at(i).y() - y_vec->back());

      s_vec->push_back(s);
      x_vec->push_back(path_points.at(i).x() - origin_.x()); 
      y_vec->push_back(path_points.at(i).y() - origin_.y()); 
    } else if (path_points.at(i).s() -  s_vec->back() >= spline_length) {
      s += spline_length;
      double s0 = path_points.at(i - 1).s();
      double s1 = path_points.at(i).s();
      double r = (s - s0) / (s1 - s0);

      s_vec->push_back(s);
      x_vec->push_back((1 - r) * path_points.at(i - 1).x() + r * path_points.at(i).x() - origin_.x()); 
      y_vec->push_back((1 - r) * path_points.at(i - 1).y() + r * path_points.at(i).y() - origin_.y()); 
    }
  }
}

void ReferenceLineProvider::ConstructPointFromSpline(
    const double s,
    pnc::CubicSplineSmoother* const spline_xs,
    pnc::CubicSplineSmoother* const spline_ys,
    PathPoint* const point) {

  auto get_kappa = [](Eigen::Vector3d const& x_dx_d2x,
                      Eigen::Vector3d const& y_dy_d2y) {
    return (x_dx_d2x(1) * y_dy_d2y(2) - y_dy_d2y(1) * x_dx_d2x(2)) /
           std::pow(x_dx_d2x(1) * x_dx_d2x(1) + y_dy_d2y(1) * y_dy_d2y(1), 1.5);
  };

  size_t piece_idx = spline_xs->CalPieceIndex(s);
  Eigen::Vector3d x_dx_d2x = spline_xs->Evaluate(s, piece_idx);
  Eigen::Vector3d y_dy_d2y = spline_ys->Evaluate(s, piece_idx);
  point->set_x(x_dx_d2x(0) + origin_.x());
  point->set_y(y_dy_d2y(0) + origin_.y());
  point->set_s(s);
  point->set_theta(std::atan2(y_dy_d2y(1), x_dx_d2x(1)));
  point->set_kappa(get_kappa(x_dx_d2x, y_dy_d2y));
  double front = s - 0.0001;
  piece_idx = spline_xs->CalPieceIndex(front);
  Eigen::Vector3d front_x_dx_d2x = spline_xs->Evaluate(front, piece_idx);
  Eigen::Vector3d front_y_dy_d2y = spline_ys->Evaluate(front, piece_idx);
  double back = s + 0.0001;
  piece_idx = spline_xs->CalPieceIndex(back);
  Eigen::Vector3d back_x_dx_d2x = spline_xs->Evaluate(back, piece_idx);
  Eigen::Vector3d back_y_dy_d2y = spline_ys->Evaluate(back, piece_idx);
  double front_kappa = get_kappa(front_x_dx_d2x, front_y_dy_d2y);
  double back_kappa = get_kappa(back_x_dx_d2x, back_y_dy_d2y);
  point->set_dkappa((back_kappa - front_kappa) / 0.0002);
}

void ReferenceLineProvider::SetLaneProperties(
    const std::shared_ptr<pnc::Routing>& routing,
    const LaneInfo& lane_info,
    const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
    ReferenceLine* const reference_line) {

  std::string lane_id = std::to_string(lane_info.lane_id());
  LaneOrder lane_order = lane_info.lane_order();

  // ID infos
  reference_line->set_id(lane_id);
  std::string left_lane_id, right_lane_id;
  GetAdjacentLaneIdByOrder(
      lane_order, lane_infos, &left_lane_id, &right_lane_id);
  reference_line->set_left_lane_id(left_lane_id);
  reference_line->set_right_lane_id(right_lane_id);
    
  // Width infos
  reference_line->set_lane_width(lane_info.width());
  double left_road_width, right_road_width;
  GetRoadWidth(lane_order, lane_infos, &left_road_width, &right_road_width);
  reference_line->set_left_road_width(left_road_width);
  reference_line->set_right_road_width(right_road_width);
  CalculateRoadWidth(reference_line);
  // reference_line->FilterRoadWidth();
    
  // speed infos
  reference_line->set_min_speed_limit(lane_info.min_speed_limit() / 3.6);
  reference_line->set_max_speed_limit(lane_info.max_speed_limit() / 3.6);

  // lane marking infos
  reference_line->set_left_lane_marking_type(left_lane_mark_.type());
  reference_line->set_right_lane_marking_type(right_lane_mark_.type());
  reference_line->set_left_lane_marking_quality(left_lane_mark_.quality());
  reference_line->set_right_lane_marking_quality(right_lane_mark_.quality());

  // lane property infos
  reference_line->set_lane_order(lane_order);
  reference_line->set_lane_type(lane_info.lane_type());
  reference_line->set_restricted_lane_type(lane_info.restricted_lane_type());
  reference_line->set_is_emergency_lane(lane_info.lane_type() ==
                                        pnc::LaneType::LAT_EMERGENCY);
  reference_line->set_is_death_lane(lane_info.is_lane_ending(),
                                    lane_info.lane_end_length());

  reference_line->set_travel_direction(pnc::TravelDirection::IN_POSITIVE_DIRECTION);
  for (int i = 0; i < lane_info.hdmap_lane_data().size(); ++i) {
    if (lane_info.hdmap_lane_data()[i].travel_direction() == pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
      reference_line->set_travel_direction(pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
      break;
    }
  }
  
  if (lane_info.hdmap_lane_data_size()) {
    ExtractSectionInfo(lane_info.hdmap_lane_data(), reference_line);
  }
  if (routing->link_ids_size() > 0) {
    reference_line->set_is_matched_routing_links(
        CheckLinkIdMatched(routing, reference_line->GetHdMapLinkIds()));
  }
  // set is_recommended_lane according to routing recommended lane_ids
  if (routing->lane_ids_size() > 0 &&
    CheckLaneIdMatched(routing, reference_line->GetHdMapLaneIds())) {
    reference_line->set_is_recommended_lane(true);
  }

  reference_line->set_platooning_property(
      PlatooningRefLineProperty::Type::LANE_CENTER_LINE,
      "", "", 0.0, 0.0);

  ADEBUG << "ref_line id: " << lane_id << ", order: " << lane_order
         << ", length: " << reference_line->length()
         << ", width: " << reference_line->lane_width()
         << ", matched_routing_links: "
         << reference_line->is_matched_routing_links()
         << ", recommended: " << reference_line->is_recommended_lane()
         << ", right_turn: " << reference_line->is_right_turn_lane()
         << ", travel_direction: " << reference_line->travel_direction()
         << ", is_death: " << reference_line->is_death_lane().first
         << ", death_dist: " << reference_line->is_death_lane().second;
}

void ReferenceLineProvider::ExtractSectionInfo (
    const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections,
    ReferenceLine* const reference_line) {

  for (int i = 0; i < sections.size(); ++i) {
    reference_line->AddHdMapLaneIds(std::to_string(sections[i].lane_id()));
    reference_line->AddHdMapLinkIds(std::to_string(sections[i].link_id()));
    auto& left_pts = sections[i].left_linemarking().pts_vehicle_coord();
    auto& right_pts = sections[i].right_linemarking().pts_vehicle_coord();
    if (left_pts.size() != 2 || right_pts.size() != 2) {
      continue;
    }

    double speed_limit = sections[i].max_speed_limit();
    RestrictedLaneType restricted_lane_type = sections[i].restricted_lane_type();
    LaneMarkingType left_lane_marking_type = sections[i].left_linemarking().line_type();
    LaneMarkingType right_lane_marking_type = sections[i].right_linemarking().line_type();

    double unit_start_x = 0.5 * (left_pts[0].x() + right_pts[0].x());
    double unit_start_y = 0.5 * (left_pts[0].y() + right_pts[0].y());
    double unit_start_s = reference_line->GetReferencePoint(unit_start_x, unit_start_y).s();
    double unit_end_x = 0.5 * (left_pts[1].x() + right_pts[1].x());
    double unit_end_y = 0.5 * (left_pts[1].y() + right_pts[1].y());
    double unit_end_s = reference_line->GetReferencePoint(unit_end_x, unit_end_y).s();

    reference_line->AddLaneMarkingType(unit_start_s, left_lane_marking_type, right_lane_marking_type);
    reference_line->AddRestrictedLaneType(unit_start_s, restricted_lane_type);
    // ADEBUG << "lane type segs: " << unit_start_s << " ~ " << unit_end_s << ": " << sections[i].lane_type();
    reference_line->AddLaneType(unit_start_s, unit_end_s, sections[i].lane_type());
    if (unit_end_s >= reference_line->length()) {
      reference_line->AddSpeedLimit(unit_start_s, reference_line->length(), speed_limit / 3.6);
      break;
    }
    reference_line->AddSpeedLimit(unit_start_s, unit_end_s, speed_limit / 3.6);
  }
}

bool ReferenceLineProvider::CheckLaneIdMatched(
    const std::shared_ptr<pnc::Routing>& routing,
    const std::vector<std::string>& lane_ids) {
  // ADEBUG << "current lane lane_ids.size = " << lane_ids.size()
  //       << ", routing lane_ids_size= " << routing->lane_ids_size();
  // for (int k = 0; k < lane_ids.size(); ++k) {
  //   ADEBUG << "lane_ids[" << k <<"], id: " << lane_ids[k];
  // }
  // int index = 0;
  // for (const auto& lane_id : routing->lane_ids()) {
  //   ADEBUG << "Routing lane_ids: [" << index++ << "], " << lane_id;
  //   if (index > 10) {
  //     ADEBUG << "index: " << index;
  //     break;
  //   }
  // }

  bool lane_id_matched = false;
  if (lane_ids.size() > 0 && routing->lane_ids_size() > 0) {
    auto lane_ids_iter = routing->lane_ids().begin();
    int j = 0;
    for (int i = 0; i < lane_ids.size(); ++i) {
      if (!lane_id_matched) {
        lane_ids_iter = std::find(routing->lane_ids().begin(),
                              routing->lane_ids().end(), lane_ids[i]);
        if (lane_ids_iter == routing->lane_ids().end()) {
          continue;
        }
        // ADEBUG << "found current lane_id: " << lane_ids[i];
        lane_id_matched = true;
      }
      if (j > 2) {  // only check three segments
        break;
      }
      if (lane_ids_iter != routing->lane_ids().end() &&
          lane_ids[i] == *lane_ids_iter) {
        // ADEBUG << "lane_ids_iter => lane_id: " << *lane_ids_iter;
        lane_ids_iter = std::next(lane_ids_iter);
        j++;
      } else {
        lane_id_matched = false;
        break;
      }
    }
  }
  ADEBUG << "Lane id match result: " << lane_id_matched;
  return lane_id_matched;
}

bool ReferenceLineProvider::CheckLinkIdMatched(
    const std::shared_ptr<pnc::Routing>& routing,
    const std::vector<std::string>& lane_link_ids) {
  // ADEBUG << "current lane_link_ids.size = " << lane_link_ids.size()
  //        << ", routing link_ids_size= " << routing->link_ids_size();
  // for (int k = 0; k < lane_link_ids.size(); ++k) {
  //   ADEBUG << "lane_link_ids[" << k << "], id: " << lane_link_ids[k];
  // }
  // int index = 0;
  // for (const auto& link_id : routing->link_ids()) {
  //   ADEBUG << "Routing link_ids: [" << index++ << "], " << link_id;
  //   if (index > 10) {
  //     ADEBUG << "index: " << index;
  //     break;
  //   }
  // }
  bool link_match_trigger = false;
  if (lane_link_ids.size() > 0 && routing->link_ids_size() > 0) {
    auto link_iter = routing->link_ids().begin();
    int j = 0;
    for (int i = 0; i < lane_link_ids.size(); ++i) {
      if (!link_match_trigger) {
        link_iter = std::find(routing->link_ids().begin(),
                              routing->link_ids().end(), lane_link_ids[i]);
        if (link_iter == routing->link_ids().end()) {
          continue;
        }
        // ADEBUG << "found current link_id: " << lane_link_ids[i];
        link_match_trigger = true;
      }
      if (j > 0) {  // only check one segments
        break;
      }
      if (link_iter != routing->link_ids().end() &&
          lane_link_ids[i] == *link_iter) {
        // ADEBUG << "link_iter id: " << *link_iter;
        link_iter = std::next(link_iter);
        j++;
      } else {
        link_match_trigger = false;
        break;
      }
    }
  }
  ADEBUG << "Link id match result: " << link_match_trigger;
  return link_match_trigger;
}

bool ReferenceLineProvider::IsRightTurnLane (
    const LaneInfo& lane_info) {
  if (lane_info.lane_type() == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
    return true;
  }

  if (lane_info.hdmap_lane_data_size() == 0) {
    return false;
  }

  for (int i = 0; i < lane_info.hdmap_lane_data().size(); ++i) {
    auto& section = lane_info.hdmap_lane_data()[i];
    auto& left_pts = section.left_linemarking().pts_vehicle_coord();
    auto& right_pts = section.right_linemarking().pts_vehicle_coord();
    if (left_pts.size() != 2 || right_pts.size() != 2) {
      continue;
    }

    double start_x = 0.5 * (left_pts[0].x() + right_pts[0].x());
    double start_y = 0.5 * (left_pts[0].y() + right_pts[0].y());

    double end_x = 0.5 * (left_pts[1].x() + right_pts[1].x());
    double end_y = 0.5 * (left_pts[1].y() + right_pts[1].y());

    pnc::Vec2d vec_1(end_x - start_x, end_y - start_y);    
    pnc::Vec2d vec_2(origin_.x() - start_x, origin_.y() - start_y);  

    double d = vec_1.InnerProd(vec_2) / vec_1.Length();

    if ((d < 0.0 && std::hypot(start_x - origin_.x(), start_y - origin_.y()) > 30.0) || 
        (d > 1.0 && std::hypot(end_x - origin_.x(), end_y - origin_.y()) > 30.0)) {
      continue;
    }

    if (section.lane_type() == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      return true;
    }
  }
  return false;
}

bool ReferenceLineProvider::IsUTurnLane (
    const LaneInfo& lane_info) {

  if (lane_info.hdmap_lane_data_size() == 0) {
    return false;
  }

  for (int i = 0; i < lane_info.hdmap_lane_data().size(); ++i) {
    auto& section = lane_info.hdmap_lane_data()[i];
    auto& left_pts = section.left_linemarking().pts_vehicle_coord();
    auto& right_pts = section.right_linemarking().pts_vehicle_coord();
    if (left_pts.size() != 2 || right_pts.size() != 2) {
      continue;
    }

    double start_x = 0.5 * (left_pts[0].x() + right_pts[0].x());
    double start_y = 0.5 * (left_pts[0].y() + right_pts[0].y());

    double end_x = 0.5 * (left_pts[1].x() + right_pts[1].x());
    double end_y = 0.5 * (left_pts[1].y() + right_pts[1].y());

    pnc::Vec2d vec_1(end_x - start_x, end_y - start_y);    
    pnc::Vec2d vec_2(origin_.x() - start_x, origin_.y() - start_y);  

    double d = vec_1.InnerProd(vec_2) / vec_1.Length();

    if ((d < 0.0 && std::hypot(start_x - origin_.x(), start_y - origin_.y()) > 30.0) || 
        (d > 1.0 && std::hypot(end_x - origin_.x(), end_y - origin_.y()) > 30.0)) {
      continue;
    }

    if (section.lane_type() == pnc::LaneType::LAT_U_TURN_LANE) {
      return true;
    }
  }
  return false;
}

bool ReferenceLineProvider::IsEgoLaneMarkingInvalid(
    const pnc::EmLanes& em_lanes) {
  const Vec2d ego(em_localize_.x, em_localize_.y);
  const LaneInfo* ego_lane = nullptr;
  double min_distance = std::numeric_limits<double>::infinity();
  for (const auto& lane_info : em_lanes.lane_info()) {
    const auto& pts = lane_info.pts_center();
    for (int i = 0; i + 1 < pts.size(); ++i) {
      const LineSegment2d segment(Vec2d(pts[i].x(), pts[i].y()),
                                  Vec2d(pts[i + 1].x(), pts[i + 1].y()));
      const double distance = segment.DistanceTo(ego);
      if (distance < min_distance) {
        min_distance = distance;
        ego_lane = &lane_info;
      }
    }
  }
  // 没有车道就判断不了，边界照常用。
  if (ego_lane == nullptr) {
    return false;
  }

  LaneMark left_mark;
  LaneMark right_mark;
  const bool left_invalid =
      GetLaneMarkbyId(ego_lane->leftline_id(), em_lanes.lane_mark(),
                      &left_mark) &&
      left_mark.quality() == pnc::LaneMarkingQuality::MARKING_INVALID;
  const bool right_invalid =
      GetLaneMarkbyId(ego_lane->rightline_id(), em_lanes.lane_mark(),
                      &right_mark) &&
      right_mark.quality() == pnc::LaneMarkingQuality::MARKING_INVALID;
  return left_invalid || right_invalid;
}

void ReferenceLineProvider::ConstrucRoadBoundary(
    const google::protobuf::RepeatedPtrField<Point2D>& left_boundary,
    const google::protobuf::RepeatedField<int>& left_types,
    const google::protobuf::RepeatedPtrField<Point2D>& right_boundary,
    const google::protobuf::RepeatedField<int>& right_types) {
  google::protobuf::RepeatedPtrField<Point2D> temp_left = left_boundary;
  google::protobuf::RepeatedPtrField<Point2D> temp_right = right_boundary;
  if (config_.enable_pose_correction() && !FLAGS_use_utm_coordinate) {
    TransformCoordinate(&temp_left);
    TransformCoordinate(&temp_right);
  }

  // 两侧各自构建，本帧没有的一侧就是空。类型数和点数对不上时记成 NONE。
  // EM 的边界有时一段段倒着走、和正向段重叠（L4-41507），按线段方向判路内外
  // 会判反：比上一段往回走的点丢掉。返回丢掉的点数。
  const auto build_side =
      [](const google::protobuf::RepeatedPtrField<Point2D>& points,
         const google::protobuf::RepeatedField<int>& types,
         std::vector<LineSegment2d>* const segments,
         std::vector<int>* const point_types) {
        if (points.size() < 2) {
          return 0;
        }
        const bool has_type = types.size() == points.size();
        std::vector<Vec2d> kept;
        int dropped = 0;
        for (int i = 0; i < points.size(); ++i) {
          const Vec2d p(points[i].x(), points[i].y());
          if (kept.size() >= 2) {
            const Vec2d dir = kept.back() - kept[kept.size() - 2];
            const double len = dir.Length();
            if (len > pnc::kMathEpsilon &&
                (p - kept.back()).InnerProd(dir) / len <
                    -kRoadEdgeFoldBackTolerance) {
              ++dropped;
              continue;
            }
          }
          if (!kept.empty()) {
            segments->emplace_back(kept.back(), p);
          }
          kept.push_back(p);
          point_types->push_back(
              has_type ? types.Get(i)
                       : static_cast<int>(pnc::ROAD_BOUNDARY_TYPE_NONE));
        }
        if (kept.size() < 2) {
          segments->clear();
          point_types->clear();
        }
        return dropped;
      };
  const int left_dropped = build_side(temp_left, left_types,
                                      &left_road_boudary_,
                                      &left_road_boudary_types_);
  const int right_dropped = build_side(temp_right, right_types,
                                       &right_road_boudary_,
                                       &right_road_boudary_types_);
  if (left_dropped > 0 || right_dropped > 0) {
    ADEBUG << "Road boundary folds back, dropped points left=" << left_dropped
           << " right=" << right_dropped;
  }
}

void ReferenceLineProvider::CalculateRoadWidth(
    ReferenceLine* const reference_line) {
  
  if (left_road_boudary_.empty() && right_road_boudary_.empty()) {
    AERROR << "road boundary error. both sides are empty.";
    return;
  }

  // 剖面还没写入，这里读到的是按车道数算的路宽，给缺边界的一侧兜底。
  double count_left_width = 0.0;
  double count_right_width = 0.0;
  reference_line->GetRoadWidth(0.0, &count_left_width, &count_right_width);

  double lane_width = reference_line->lane_width() / 2.0 + 0.2;
  double left_width = lane_width;
  double right_width = lane_width;

  const auto& reference_points = reference_line->reference_points();
  for (const auto& pt : reference_points) {
    if (left_road_boudary_.empty()) {
      left_width = count_left_width;
    } else {
      Distance(pt.x(), pt.y(), left_road_boudary_, &left_width);
    }
    if (right_road_boudary_.empty()) {
      right_width = count_right_width;
    } else {
      Distance(pt.x(), pt.y(), right_road_boudary_, &right_width);
    }
    reference_line->AddRoadWidth(
        pt.s(),
        std::fmax(lane_width, left_width),
        std::fmax(lane_width, right_width));
  }
}

void ReferenceLineProvider::CalculateRoadBoundary(
    ReferenceLine* const reference_line) const {
  if (reference_line == nullptr ||
      (left_road_boudary_.empty() && right_road_boudary_.empty())) {
    return;
  }
  // 最近点取离得近的那个端点的类型。
  const auto point_type = [](const std::vector<int>& types, const size_t index,
                             const double ratio) {
    const size_t i = ratio < 0.5 ? index : index + 1;
    return static_cast<pnc::RoadBoundaryPointType>(
        i < types.size() ? types[i] : pnc::ROAD_BOUNDARY_TYPE_NONE);
  };
  for (const auto& pt : reference_line->reference_points()) {
    const Vec2d point(pt.x(), pt.y());
    RoadBoundarySection section;
    section.s = pt.s();
    double distance = 0.0;
    size_t index = 0U;
    double ratio = 0.0;
    if (NearestRoadEdge(point, left_road_boudary_, &distance, &index,
                        &ratio)) {
      section.left_width = distance;
      section.left_type = point_type(left_road_boudary_types_, index, ratio);
    }
    if (NearestRoadEdge(point, right_road_boudary_, &distance, &index,
                        &ratio)) {
      section.right_width = distance;
      section.right_type = point_type(right_road_boudary_types_, index, ratio);
    }
    reference_line->AddRoadBoundary(section);
  }
}

std::shared_ptr<const RoadBoundaryGeometry>
ReferenceLineProvider::BuildRoadBoundaryGeometry() const {
  if (left_road_boudary_.empty() && right_road_boudary_.empty()) {
    return nullptr;
  }
  const auto pack = [](const std::vector<LineSegment2d>& segments,
                       const std::vector<int>& types,
                       std::vector<Vec2d>* const points,
                       std::vector<pnc::RoadBoundaryPointType>* const
                           point_types) {
    if (segments.empty()) {
      return;
    }
    points->push_back(segments.front().start());
    for (const auto& segment : segments) {
      points->push_back(segment.end());
    }
    for (size_t i = 0; i < points->size(); ++i) {
      point_types->push_back(static_cast<pnc::RoadBoundaryPointType>(
          i < types.size() ? types[i] : pnc::ROAD_BOUNDARY_TYPE_NONE));
    }
  };
  auto geometry = std::make_shared<RoadBoundaryGeometry>();
  pack(left_road_boudary_, left_road_boudary_types_, &geometry->left,
       &geometry->left_types);
  pack(right_road_boudary_, right_road_boudary_types_, &geometry->right,
       &geometry->right_types);
  return geometry;
}

bool ReferenceLineProvider::NearestRoadEdge(
    const Vec2d& point, const std::vector<LineSegment2d>& segments,
    double* const distance, size_t* const index, double* const ratio) {
  bool found = false;
  double best = kRoadEdgeSearchRange;
  for (size_t i = 0; i < segments.size(); ++i) {
    const auto& seg = segments[i];
    if (seg.center().DistanceTo(point) > best + 0.5 * seg.length()) {
      continue;
    }
    Vec2d nearest;
    const double d = seg.DistanceTo(point, &nearest);
    if (d >= best) {
      continue;
    }
    best = d;
    *distance = d;
    *index = i;
    *ratio = seg.length() > pnc::kMathEpsilon
                 ? nearest.DistanceTo(seg.start()) / seg.length()
                 : 0.0;
    found = true;
  }
  return found;
}

std::shared_ptr<const TollGateAvmRoadBoundaryData>
ReferenceLineProvider::BuildTollGateAvmRoadBoundaryData(
    const pnc::EmLanes& em_lanes) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Build toll-gate AVM road boundary: left_points="
         << em_lanes.left_road_boudary_size()
         << ", left_types=" << em_lanes.left_road_boundary_types_size()
         << ", right_points=" << em_lanes.right_road_boudary_size()
         << ", right_types=" << em_lanes.right_road_boundary_types_size();
#endif
  const bool apply_pose_correction =
      config_.enable_pose_correction() && !FLAGS_use_utm_coordinate;
  double cos_theta = 1.0;
  double sin_theta = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  if (apply_pose_correction) {
    const double x_diff_map = pnc_localize_.x - em_localize_.x;
    const double y_diff_map = pnc_localize_.y - em_localize_.y;
    const double cos_map_veh = std::cos(em_localize_.heading);
    const double sin_map_veh = std::sin(em_localize_.heading);
    const double x_diff_veh =
        cos_map_veh * x_diff_map + sin_map_veh * y_diff_map;
    const double y_diff_veh =
        -sin_map_veh * x_diff_map + cos_map_veh * y_diff_map;
    const double heading_diff = pnc_localize_.heading - em_localize_.heading;
    cos_theta = std::cos(heading_diff);
    sin_theta = -std::sin(heading_diff);
    tx = -(cos_theta * x_diff_veh - sin_theta * y_diff_veh);
    ty = -(sin_theta * x_diff_veh + cos_theta * y_diff_veh);
  }

  auto boundary_data = std::make_shared<TollGateAvmRoadBoundaryData>();
  auto build_side = [apply_pose_correction, cos_theta, sin_theta, tx, ty](
                        const google::protobuf::RepeatedPtrField<Point2D>& raw,
                        const google::protobuf::RepeatedField<int>& types,
                        const bool is_left,
                        const char* const side) {
    std::vector<TollGateAvmRoadBoundaryPoint> boundary;
    if (raw.empty() || raw.size() != types.size()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Toll-gate AVM " << side << " boundary rejected: points="
             << raw.size() << ", types=" << types.size();
#endif
      return boundary;
    }
    boundary.reserve(static_cast<size_t>(raw.size()));
    double previous_relative_s = -std::numeric_limits<double>::infinity();
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    size_t curb_count = 0U;
#endif
    for (int i = 0; i < raw.size(); ++i) {
      const double relative_s = raw.Get(i).x();
      const double relative_l = raw.Get(i).y();
      const int raw_type = types.Get(i);
      const bool lateral_position_valid = is_left
          ? relative_l >= -pnc::kMathEpsilon &&
                relative_l <= kTollGateAvmLateralRange + pnc::kMathEpsilon
          : relative_l <= pnc::kMathEpsilon &&
                relative_l >= -kTollGateAvmLateralRange - pnc::kMathEpsilon;
      if (!std::isfinite(relative_s) || !std::isfinite(relative_l) ||
          relative_s < -pnc::kMathEpsilon ||
          relative_s > kTollGateAvmForwardRange + pnc::kMathEpsilon ||
          !lateral_position_valid ||
          raw_type < static_cast<int>(pnc::ROAD_BOUNDARY_TYPE_NONE) ||
          raw_type > static_cast<int>(pnc::ROAD_BOUNDARY_TYPE_DITCH)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ADEBUG << "Toll-gate AVM " << side
               << " boundary rejected: invalid point at index=" << i
               << ", relative_s=" << relative_s
               << ", relative_l=" << relative_l
               << ", type=" << raw_type;
#endif
        boundary.clear();
        return boundary;
      }
      TollGateAvmRoadBoundaryPoint point;
      point.relative_s = relative_s;
      if (point.relative_s + pnc::kMathEpsilon < previous_relative_s) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ADEBUG << "Toll-gate AVM " << side
               << " boundary rejected: non-monotonic relative_s at index="
               << i << ", previous=" << previous_relative_s
               << ", current=" << point.relative_s;
#endif
        boundary.clear();
        return boundary;
      }
      previous_relative_s = point.relative_s;
      double planning_x = relative_s;
      double planning_y = relative_l;
      if (apply_pose_correction) {
        planning_x = cos_theta * relative_s - sin_theta * relative_l + tx;
        planning_y = sin_theta * relative_s + cos_theta * relative_l + ty;
      }
      if (!std::isfinite(planning_x) || !std::isfinite(planning_y)) {
        boundary.clear();
        return boundary;
      }
      point.xy = pnc::Vec2d(planning_x, planning_y);
      point.type = static_cast<pnc::RoadBoundaryPointType>(raw_type);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      if (point.type == pnc::ROAD_BOUNDARY_TYPE_CURB) {
        ++curb_count;
      }
#endif
      boundary.emplace_back(point);
    }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate AVM " << side << " boundary built: points="
           << boundary.size() << ", curb_points=" << curb_count
           << ", relative_s_range=[" << boundary.front().relative_s << ", "
           << boundary.back().relative_s << "]";
#endif
    return boundary;
  };
  boundary_data->left_boundary =
      build_side(em_lanes.left_road_boudary(),
                 em_lanes.left_road_boundary_types(), true, "left");
  boundary_data->right_boundary =
      build_side(em_lanes.right_road_boudary(),
                 em_lanes.right_road_boundary_types(), false, "right");
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Build toll-gate AVM road boundary finished: left_points="
         << boundary_data->left_boundary.size()
         << ", right_points=" << boundary_data->right_boundary.size()
         << ", usable="
         << (!boundary_data->left_boundary.empty() ||
             !boundary_data->right_boundary.empty());
#endif
  if (boundary_data->left_boundary.empty() &&
      boundary_data->right_boundary.empty()) {
    return nullptr;
  }
  return boundary_data;
}

void ReferenceLineProvider::Distance(
    const double x, const double y,
    const std::vector<LineSegment2d>& line,
    double* const min_distance) {
  *min_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < line.size(); ++i) {
    double distance_temp = line[i].DistanceTo(Vec2d(x, y));
    if (distance_temp < *min_distance) {
      *min_distance = distance_temp;
    }
  }
}

double ReferenceLineProvider::ProjectionDistance(
    const double x, const double y,
    const Point2D& p0, const Point2D& p1) {
  double v0x = x - p0.x();
  double v0y = y - p0.y();

  double v1x = p1.x() - p0.x();
  double v1y = p1.y() - p0.y();

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double cross = v0x * v1y - v1x * v0y;

  return std::fabs(cross / v1_norm);
}

}  // namespace planning
}  // namespace deepway
