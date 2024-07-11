/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"

#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"
#include "pnc_map/discrete_points_math.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "pnc_map/data_pool.h"
#include "common/file/file.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {

using deepway::pnc::RestrictedLaneType;
using deepway::pnc::LaneMarkingType;

bool ReferenceLineProvider::Start() { 
  pnc::File::GetProtoConfig<PncMapConfig>(
      FLAGS_pnc_map_config_file, &config_);
  AINFO << "pnc map config: ";
  AINFO << config_.DebugString();
  topology_cognition_.Init(config_.topology_cognition_config());
  return true;
}

bool ReferenceLineProvider::CreateReferenceLines(
    const std::shared_ptr<pnc::Routing>& routing,
    const std::shared_ptr<pnc::EmLanes>& em_lanes,
    std::list<ReferenceLine>* const reference_lines) {

  double start = pnc::Time::NowInSeconds();
  if (!reference_lines) {
    AERROR << "reference_lines is nullptr!";
    return false;
  }
  reference_lines->clear();

  em_localize_.x = em_lanes->em_pose().x();
  em_localize_.y = em_lanes->em_pose().y();
  em_localize_.heading = em_lanes->em_pose().theta();
  pnc_localize_ = pnc::TruckStateProvider::localize_pose();
  
  for (const auto& lane_info : em_lanes->lane_info()) {
    ReferenceLine reference_line;

    // get lane id
    int lane_id = lane_info.lane_id();
    int left_lane_mark_id = lane_info.leftline_id();
    int right_lane_mark_id = lane_info.rightline_id();

    bool is_right_turn_lane = IsRightTurnLane(lane_info);
    ADEBUG << "is_right_turn_lane: " << is_right_turn_lane;

    // check link match
    if (routing->link_ids_size() && lane_info.hdmap_lane_data_size()) {
      if (!LinkIdMatched(routing, lane_info.hdmap_lane_data())) {
        AERROR << "Link id matched failed!";
        continue;
      }
    }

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

    if (config_.enable_pose_correction()) {
      TransformCoordinate(&path_points);
    }

    if (config_.enable_smooth()) {
      bool status = SmoothRefrenceLine(is_right_turn_lane, &path_points);
      if (!status) {
        AERROR << "Reference Line smoother failed.";
        continue;
      }
    }
    reference_line.set_path_points(path_points);

    SetLaneProperties(lane_info, em_lanes->lane_info(), &reference_line);

    reference_lines->emplace_back(reference_line);
  }
  ADEBUG << "reference_line size: " << reference_lines->size();

  topology_cognition_.Process(*reference_lines);

  time_delay_ms_ = (pnc::Time::NowInSeconds() - start) * 1000.0;
  ADEBUG << "Cost Time of Reference Line Provider is: " << time_delay_ms_ << "ms";
  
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

  int num = line.size();
  std::vector<std::pair<double, double>> xy_points(num);
  for (int i = 0; i < num; ++i) {
    xy_points[i].first = line[i].x();
    xy_points[i].second = line[i].y();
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

void ReferenceLineProvider::TrimPathPoints(
    std::vector<PathPoint>* const path_points) {
  
  std::vector<PathPoint>::iterator ego_iter, back_trimed_iter, forward_trimed_iter;
  ego_iter = path_points->begin();
  double min_dis = std::numeric_limits<double>::infinity();
  for (auto iter = path_points->begin(); iter != path_points->end(); ++iter) {
    double dis = iter->x() * iter->x() + iter->y() * iter->y();
    if (std::fabs(iter->theta()) < M_PI / 3.0 && dis < min_dis) {
      min_dis = dis;
      ego_iter = iter;
    }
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
    std::vector<PathPoint>* const path_points) {
  if (!path_points || path_points->size() < 2) {
    AERROR << "Origin reference line ptr is null or size < 2.";
    return false;
  }

  std::vector<double> s_vec, x_vec, y_vec;
  SmoothPointsSample(*path_points, &s_vec, &x_vec, &y_vec);

  Eigen::Map<Eigen::VectorXd> s_data(s_vec.data(), s_vec.size());
  Eigen::Map<Eigen::VectorXd> x_data(x_vec.data(), x_vec.size());
  Eigen::Map<Eigen::VectorXd> y_data(y_vec.data(), y_vec.size());

  double weight_position = config_.weight_position();
  if (is_right_turn_lane) {
    weight_position *= config_.weight_position_ratio();;
  }

  pnc::CubicSplineSmoother spline_xs, spline_ys;
  spline_xs.Init(s_data, x_data, weight_position);
  spline_ys.Init(s_data, y_data, weight_position);

  std::vector<PathPoint> smoothed_path_points;
  pnc::PathPoint path_point;
  for (double s = s_vec.front(); s <= s_vec.back(); s += config_.resolution()) {
    ConstructPointFromSpline(s, &spline_xs, &spline_ys, &path_point);
    smoothed_path_points.push_back(path_point);
  }

  *path_points = smoothed_path_points;
  return true;
}

void ReferenceLineProvider::SmoothPointsSample(
    const std::vector<PathPoint>& path_points,
    std::vector<double>* const s_vec,
    std::vector<double>* const x_vec,
    std::vector<double>* const y_vec) {
  s_vec->clear();
  x_vec->clear();
  y_vec->clear();

  constexpr double kSplineOrder = 3;
  const double spline_length = std::fmin(
      (path_points.back().s() - path_points.front().s()) / kSplineOrder, 
      config_.spline_length());
  
  int num = static_cast<int>(path_points.size());
  double s = 0.0;
  for (int i = 0; i < num; ++i) {
    if (i == 0) {
      s_vec->push_back(path_points.at(i).s());
      x_vec->push_back(path_points.at(i).x()); 
      y_vec->push_back(path_points.at(i).y());
    } else if (path_points.at(i).s() -  s_vec->back() >= spline_length) {
      s += spline_length;
      double s0 = path_points.at(i - 1).s();
      double s1 = path_points.at(i).s();
      double r = (s - s0) / (s1 - s0);

      s_vec->push_back(s);
      x_vec->push_back((1 - r) * path_points.at(i - 1).x() + r * path_points.at(i).x()); 
      y_vec->push_back((1 - r) * path_points.at(i - 1).y() + r * path_points.at(i).y()); 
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
  point->set_x(x_dx_d2x(0));
  point->set_y(y_dy_d2y(0));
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
    
  // speed infos
  reference_line->set_min_speed_limit(lane_info.min_speed_limit() / 3.6);
  reference_line->set_max_speed_limit(lane_info.max_speed_limit() / 3.6);

  // lane marking infos
  reference_line->set_left_lane_marking_type(left_lane_mark_.type());
  reference_line->set_right_lane_marking_type(right_lane_mark_.type());

  ADEBUG << "reference_line id: " << lane_id << ", order: " << lane_order
         << ", length: " << reference_line->length();
  // lane property infos
  reference_line->set_lane_order(lane_order);
  reference_line->set_lane_type(lane_info.lane_type());
  reference_line->set_restricted_lane_type(lane_info.restricted_lane_type());
  reference_line->set_is_emergency_lane(lane_info.lane_type() ==
                                        pnc::LaneType::LAT_EMERGENCY);
  reference_line->set_is_death_lane(lane_info.is_lane_ending(),
                                    lane_info.lane_end_length());
  //TODO(mpt): get from map egine
  reference_line->set_is_recommended_lane(false);  // will be deleted !!!
  
  if (lane_info.hdmap_lane_data_size()) {
    ExtractSectionInfo(lane_info.hdmap_lane_data(), reference_line);
  }
}

void ReferenceLineProvider::ExtractSectionInfo (
    const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections,
    ReferenceLine* const reference_line) {

  for (int i = 0; i < sections.size(); ++i) {
    reference_line->AddHdMapLaneIds(std::to_string(sections[i].lane_id()));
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
    reference_line->AddLaneType(unit_start_s, sections[i].lane_type());
    if (unit_end_s >= reference_line->length()) {
      reference_line->AddSpeedLimit(unit_start_s, reference_line->length(), speed_limit / 3.6);
      break;
    }
    reference_line->AddSpeedLimit(unit_start_s, unit_end_s, speed_limit / 3.6);
  }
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
    pnc::Vec2d vec_2(-start_x, -start_y);  

    double d = vec_1.InnerProd(vec_2) / vec_1.Length();

    if ((d < 0.0 && std::hypot(start_x, start_y) > 30.0) || 
        (d > 1.0 && std::hypot(end_x, end_y) > 30.0)) {
      continue;
    }

    if (section.lane_type() == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      return true;
    }
  }
  return false;
}

bool ReferenceLineProvider::LinkIdMatched(
    const std::shared_ptr<pnc::Routing>& routing,
    const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections){

  ADEBUG << "map section.size = " << sections.size()
        << " ;routing link_ids_size= " << routing->link_ids_size();

  for (int k = 0; k < sections.size(); ++k) {
    ADEBUG << "section[" << k <<"], link_id: " << sections[k].link_id();
  }

  int j = 0;
  for (const auto& link_id : routing->link_ids()) {
    ADEBUG << "Routing link_ids: [" << j++ << "], " << link_id;
  }

  if (sections.size() > 0 && routing->link_ids_size() > 0) {
    int i = sections.size() - 1;
    auto link_iterator = std::find(routing->link_ids().begin(),
                                routing->link_ids().end(),
                                std::to_string(sections[i].link_id()));
    if (link_iterator != routing->link_ids().end()) {
      ADEBUG << " Link id matched success.";
      return true;
    } else {
      return false;
    }

  } else {
    ADEBUG << " link useful size less than 0!";
    return false;
  }

}

}  // namespace planning
}  // namespace deepway
