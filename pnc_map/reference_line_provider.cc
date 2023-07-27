/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"

#include "common/logger/logger.h"
#include "common/math/curve_math.h"
#include "common/math/line_segments.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "pnc_map/data_pool.h"
#include "pnc_map/hdmap_server/hdmap_server.h"

namespace deepway {
namespace pnc_map {

bool ReferenceLineProvider::CreateReferenceLines(
    const pnc::TruckState& truck_state,
    std::list<ReferenceLine>* reference_lines) {
  if (!reference_lines) {
    AINFO << "reference_lines is nullptr !";
    return false;
  }
  auto hdmap_server = pnc_map::HDMapServer::GetInstance();

  auto localize_pose = pnc::TruckStateProvider::localize_pose();

  int lane_id =
      hdmap_server->GetNearestLaneId(localize_pose.x, localize_pose.y,
                                     localize_pose.heading, last_ego_lane_id_);
  last_ego_lane_id_ = lane_id;

  // cal right id
  int current_id = lane_id;
  while (true) {
    int id = hdmap_server->GetRightId(current_id);
    if (id > 0) {
      current_id = id;
    } else {
      break;
    }
  }

  int lane_order = 1;
  while (true) {
    const auto& lane = hdmap_server->GetLane(current_id);
    int left_id = hdmap_server->GetLeftId(current_id);
    int right_id = hdmap_server->GetRightId(current_id);

    // generate refline
    ReferenceLine ref_line;

    ref_line.set_id(std::to_string(current_id));
    ref_line.set_left_lane_id(left_id > 0.0 ? std::to_string(left_id) : "");
    ref_line.set_right_lane_id(right_id > 0.0 ? std::to_string(right_id) : "");
    ref_line.set_lane_width(3.5);  // m
    ref_line.set_left_road_width(10.0);
    ref_line.set_right_road_width(10.0);
    ref_line.set_min_speed_limit(0.0);   // m/s
    ref_line.set_max_speed_limit(28.0);  // m/s  (100km/h)
    ref_line.set_left_lane_marking_type(
        pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
    ref_line.set_right_lane_marking_type(
        pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
    ref_line.set_restricted_lane_type(
        pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE);
    ref_line.set_lane_order(pnc::LaneOrder(lane_order));
    ref_line.set_is_emergency_lane(false);
    ref_line.set_is_death_lane(false);
    ref_line.set_is_recommended_lane(false);

    // path_points
    std::vector<pnc::Vec2d> points;
    const std::vector<int>& predecessor_ids =
        hdmap_server->GetPredecessorIds(current_id);
    if (!predecessor_ids.empty()) {
      int id = predecessor_ids.front();
      const auto& pre_lane = hdmap_server->GetLane(id);
      points.insert(points.end(), pre_lane.center_line.begin(),
                    pre_lane.center_line.end());
    }
    points.insert(points.end(), lane.center_line.begin(),
                  lane.center_line.end());

    double succ_lane_length = 0.0;
    std::vector<int> successor_ids = hdmap_server->GetSuccessorIds(current_id);
    while (succ_lane_length < 100 && !successor_ids.empty()) {
      int id = successor_ids.front();
      const auto& succ_lane = hdmap_server->GetLane(id);
      points.insert(points.end(), succ_lane.center_line.begin(),
                    succ_lane.center_line.end());
      succ_lane_length += succ_lane.length;
      successor_ids = hdmap_server->GetSuccessorIds(id);
    }

    double s, l;
    pnc::LineSegments line_segments(points);
    line_segments.GetProjection({localize_pose.x, localize_pose.y}, &s, &l);

    double x, y;
    double start_s = s - 20.0;
    int start_index = 0;
    line_segments.GetXY(start_s, &x, &y, &start_index);

    double end_s = s + 100.0;
    int end_index = 0;
    line_segments.GetXY(end_s, &x, &y, &end_index);

    std::vector<double> headings, accu_s, kappa, dkappa, ddkappa;
    std::vector<pnc::Vec2d> new_points(points.begin() + start_index,
                                       points.begin() + end_index + 1);

    // change local to vehicle
    double xx, yy;
    for (auto& it : new_points) {
      xx = it.x();
      yy = it.y();
      pnc::TransformLocalToVehicleCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &xx, &yy);
      it.set_x(xx);
      it.set_y(yy);
    }

    ComputePathPointsProfile(&new_points, &headings, &accu_s, &kappa, &dkappa, &ddkappa);

    // if (!ComputePathPointsProfile(new_points, &headings, &accu_s, &kappa,
    //                               &dkappa, &ddkappa)) {
    //   AINFO << "ComputePathPointProfile failed";
    //   return false;
    // }

    std::vector<pnc::PathPoint> path_points;
    for (std::size_t i = 0; i < new_points.size(); i++) {
      pnc::PathPoint path_point;
      path_point.set_x(new_points[i].x());
      path_point.set_y(new_points[i].y());
      path_point.set_z(0.0);
      path_point.set_theta(headings[i]);
      path_point.set_kappa(kappa[i]);
      path_point.set_dkappa(dkappa[i]);
      path_point.set_ddkappa(ddkappa[i]);
      path_point.set_s(accu_s[i]);
      path_points.push_back(std::move(path_point));
    }
    ref_line.set_path_points(path_points);

    // speed_limit
    ref_line.AddSpeedLimit(0.0, ref_line.length(), 28.0);

    reference_lines->push_back(ref_line);

    // update id
    int id = hdmap_server->GetLeftId(current_id);
    if (id > 0) {
      current_id = id;
    } else {
      break;
    }
    lane_order++;
  }

  // update refline_id
  int index = 0;
  for (auto iter = reference_lines->begin(); iter != reference_lines->end();
       iter++) {
    auto last_iter = reference_lines->end();
    last_iter--;
    // current id
    iter->set_id(std::to_string(index));

    // right_id
    if (iter == reference_lines->begin()) {
      iter->set_right_lane_id("");
    } else {
      iter->set_right_lane_id(std::to_string(index - 1));
    }

    // left_id
    if (iter == last_iter) {
      iter->set_left_lane_id("");
    } else {
      iter->set_left_lane_id(std::to_string(index + 1));
    }

    index++;
  }

  DataPool::Instance()->set_reference_lines(*reference_lines);
  return true;
}

bool ReferenceLineProvider::CreateReferenceLines(
    const std::shared_ptr<pnc::EmLanes>& em_lines,
    std::list<ReferenceLine>* reference_lines) {
  auto get_lane_mark = [&](pnc::LaneMark& lane_mark, int id) {
    bool found = false;
    for (const auto& tmp : em_lines->lane_mark()) {
      if (tmp.id() == id) {
        found = true;
        lane_mark = tmp;
        break;
      }
    }

    return found;
  };

  if (!reference_lines) {
    AERROR << "reference_lines is nullptr!";
    return false;
  }

  reference_lines->clear();
  auto lane_process = pnc_map::LaneProcess::GetInstance();

  for (const auto& lane : em_lines->lane_info()) {
    ReferenceLine ref_line{};

    // get lane id
    int lane_id = lane.lane_id();
    int left_id = lane.leftline_id();
    int right_id = lane.rightline_id();

    // get side lane marks
    pnc::LaneMark left_lm, right_lm;
    bool can_get_left = get_lane_mark(left_lm, left_id);
    bool can_get_right = get_lane_mark(right_lm, right_id);
    if (!can_get_left || !can_get_right) {
      AERROR << "Lane " << lane_id << " get left or right lanemark failed.";
      continue;
    }

    // lane process
    if (!lane_process->Process(left_lm, right_lm, lane, ref_line)) {
      // ::apollo::os::computing::AlarmController::Instance()->Publish(
      //     "RELATIVE_MAP", "W_PNC_RM_LANE_GENERATE_FAILED", "generate
      //     centerline failed!!");
      AERROR << "Current lane " << lane_id << " generate centerline failed.";
      continue;
    }

    ref_line.set_id(std::to_string(lane_id));
    auto left_lane =
        std::find_if(em_lines->lane_info().begin(), em_lines->lane_info().end(),
                     [&](const pnc::LaneInfo& l) {
                       return l.lane_order() == lane.lane_order() + 1;
                     });
    auto has_left_lane = left_lane != em_lines->lane_info().end();
    auto right_lane =
        std::find_if(em_lines->lane_info().begin(), em_lines->lane_info().end(),
                     [&](const pnc::LaneInfo& l) {
                       return l.lane_order() == lane.lane_order() - 1;
                     });
    auto has_right_lane = right_lane != em_lines->lane_info().end();
    ref_line.set_left_lane_id(has_left_lane ? std::to_string(left_lane->lane_id()) : "");
    ref_line.set_right_lane_id(has_right_lane ? std::to_string(right_lane->lane_id()) : "");
    ref_line.set_lane_width(lane.width());
    ref_line.set_left_road_width(has_left_lane ? left_lane->width() : 10.0);
    ref_line.set_right_road_width(has_right_lane ? right_lane->width() : 10.0);
    ref_line.set_min_speed_limit(lane.min_speed_limit());
    ref_line.set_max_speed_limit(lane.max_speed_limit());
    ref_line.set_left_lane_marking_type(left_lm.type());
    ref_line.set_right_lane_marking_type(right_lm.type());
    ref_line.set_restricted_lane_type(lane.restricted_lane_type());
    ref_line.set_lane_order(lane.lane_order());
    ref_line.set_is_emergency_lane(lane.lane_type() == pnc::LaneType::LAT_EMERGENCY);
    ref_line.set_is_death_lane(lane.is_lane_ending());
    ref_line.set_is_recommended_lane(false);  // will be deleted !!!

    ref_line.AddSpeedLimit(0.0, ref_line.length(), lane.max_speed_limit());
    reference_lines->emplace_back(ref_line);
  }

  DataPool::Instance()->set_reference_lines(*reference_lines);
  return true;
}

bool ReferenceLineProvider::ComputePathPointsProfile(
    const std::vector<pnc::Vec2d>& points, std::vector<double>* const headings,
    std::vector<double>* const accu_s, std::vector<double>* const kappa,
    std::vector<double>* const dkappa, std::vector<double>* const ddkappa) {
  ACHECK(headings);
  ACHECK(accu_s);
  ACHECK(kappa);
  ACHECK(dkappa);
  headings->clear();
  accu_s->clear();
  kappa->clear();
  dkappa->clear();
  ddkappa->clear();

  std::size_t size = points.size();
  if (size < 2) {
    return false;
  }

  std::vector<double> dxs;
  std::vector<double> dys;
  std::vector<double> y_over_s_first_derivatives;
  std::vector<double> x_over_s_first_derivatives;
  std::vector<double> y_over_s_second_derivatives;
  std::vector<double> x_over_s_second_derivatives;
  std::vector<double> y_over_s_third_derivatives;
  std::vector<double> x_over_s_third_derivatives;

  // dxs dys
  for (std::size_t i = 0; i < size; i++) {
    double x_delta = 0.0;
    double y_delta = 0.0;
    if (i == 0) {
      x_delta = points[i + 1].x() - points[i].x();
      y_delta = points[i + 1].y() - points[i].y();
    } else if (i == size - 1) {
      x_delta = points[i].x() - points[i - 1].x();
      y_delta = points[i].y() - points[i - 1].y();
    } else {
      x_delta = 0.5 * (points[i + 1].x() - points[i - 1].x());
      y_delta = 0.5 * (points[i + 1].y() - points[i - 1].y());
    }
    dxs.push_back(std::move(x_delta));
    dys.push_back(std::move(y_delta));
  }

  // headings
  for (std::size_t i = 0; i < size; i++) {
    headings->push_back(std::atan2(dys[i], dxs[i]));
  }

  // accu_s
  double dis = 0.0;
  accu_s->push_back(dis);
  for (std::size_t i = 1; i < size; i++) {
    dis += points[i].DistanceTo(points[i - 1]);
    accu_s->push_back(dis);
  }

  // x_over_s_first_derivatives  y_over_s_first_derivatives
  for (std::size_t i = 0; i < size; i++) {
    double xds = 0.0;
    double yds = 0.0;
    if (i == 0) {
      xds = (points[i + 1].x() - points[i].x()) /
            (accu_s->at(i + 1) - accu_s->at(i));
      yds = (points[i + 1].y() - points[i].y()) /
            (accu_s->at(i + 1) - accu_s->at(i));
    } else if (i == size - 1) {
      xds = (points[i].x() - points[i - 1].x()) /
            (accu_s->at(i) - accu_s->at(i - 1));
      yds = (points[i].y() - points[i - 1].y()) /
            (accu_s->at(i) - accu_s->at(i - 1));
    } else {
      xds = (points[i + 1].x() - points[i - 1].x()) /
            (accu_s->at(i + 1) - accu_s->at(i - 1));
      yds = (points[i + 1].y() - points[i - 1].y()) /
            (accu_s->at(i + 1) - accu_s->at(i - 1));
    }
    x_over_s_first_derivatives.push_back(std::move(xds));
    y_over_s_first_derivatives.push_back(std::move(yds));
  }

  // x_over_s_second_derivatives  y_over_s_second_derivatives
  for (std::size_t i = 0; i < size; i++) {
    double xdds = 0.0;
    double ydds = 0.0;
    if (i == 0) {
      xdds =
          (x_over_s_first_derivatives[i + 1] - x_over_s_first_derivatives[i]) /
          (accu_s->at(i + 1) - accu_s->at(i));
      ydds =
          (y_over_s_first_derivatives[i + 1] - y_over_s_first_derivatives[i]) /
          (accu_s->at(i + 1) - accu_s->at(i));
    } else if (i == size - 1) {
      xdds =
          (x_over_s_first_derivatives[i] - x_over_s_first_derivatives[i - 1]) /
          (accu_s->at(i) - accu_s->at(i - 1));
      ydds =
          (y_over_s_first_derivatives[i] - y_over_s_first_derivatives[i - 1]) /
          (accu_s->at(i) - accu_s->at(i - 1));
    } else {
      xdds = (x_over_s_first_derivatives[i + 1] -
              x_over_s_first_derivatives[i - 1]) /
             (accu_s->at(i + 1) - accu_s->at(i - 1));
      ydds = (y_over_s_first_derivatives[i + 1] -
              y_over_s_first_derivatives[i - 1]) /
             (accu_s->at(i + 1) - accu_s->at(i - 1));
    }
    x_over_s_second_derivatives.push_back(std::move(xdds));
    y_over_s_second_derivatives.push_back(std::move(ydds));
  }

  // x_over_s_third_derivatives  y_over_s_third_derivatives
  for (std::size_t i = 0; i < size; i++) {
    double xddds = 0.0;
    double yddds = 0.0;

    if (i == 0) {
      xddds = (x_over_s_second_derivatives[i + 1] -
               x_over_s_second_derivatives[i]) /
              (accu_s->at(i + 1) - accu_s->at(i));
      yddds = (y_over_s_second_derivatives[i + 1] -
               y_over_s_second_derivatives[i]) /
              (accu_s->at(i + 1) - accu_s->at(i));
    } else if (i == size - 1) {
      xddds = (x_over_s_second_derivatives[i] -
               x_over_s_second_derivatives[i - 1]) /
              (accu_s->at(i) - accu_s->at(i - 1));
      yddds = (y_over_s_second_derivatives[i] -
               y_over_s_second_derivatives[i - 1]) /
              (accu_s->at(i) - accu_s->at(i - 1));
    } else {
      xddds = (x_over_s_second_derivatives[i + 1] -
               x_over_s_second_derivatives[i - 1]) /
              (accu_s->at(i + 1) - accu_s->at(i - 1));
      yddds = (y_over_s_second_derivatives[i + 1] -
               y_over_s_second_derivatives[i - 1]) /
              (accu_s->at(i + 1) - accu_s->at(i - 1));
    }

    x_over_s_third_derivatives.push_back(std::move(xddds));
    y_over_s_third_derivatives.push_back(std::move(yddds));
  }

  // kappa
  for (std::size_t i = 0; i < size; i++) {
    double xds = x_over_s_first_derivatives[i];
    double yds = y_over_s_first_derivatives[i];
    double xdds = x_over_s_second_derivatives[i];
    double ydds = y_over_s_second_derivatives[i];
    kappa->push_back(pnc::CurveMath::ComputeCurvature(xds, xdds, yds, ydds));
  }

  // dkappa
  for (std::size_t i = 0; i < size; i++) {
    double xds = x_over_s_first_derivatives[i];
    double yds = y_over_s_first_derivatives[i];
    double xdds = x_over_s_second_derivatives[i];
    double ydds = y_over_s_second_derivatives[i];
    double xddds = x_over_s_third_derivatives[i];
    double yddds = y_over_s_third_derivatives[i];
    dkappa->push_back(pnc::CurveMath::ComputeCurvatureDerivative(
        xds, xdds, xddds, yds, ydds, yddds));
  }

  // ddkappa
  for (std::size_t i = 0; i < size; i++) {
    double t_ddkappa = 0.0;
    if (i == 0) {
      t_ddkappa = (dkappa->at(i + 1) - dkappa->at(i)) /
                  (accu_s->at(i + 1) - accu_s->at(i));
    } else if (i == size - 1) {
      t_ddkappa = (dkappa->at(i) - dkappa->at(i - 1)) /
                  (accu_s->at(i) - accu_s->at(i - 1));
    } else {
      t_ddkappa = (dkappa->at(i + 1) - dkappa->at(i - 1)) /
                  (accu_s->at(i + 1) - accu_s->at(i - 1));
    }
    ddkappa->push_back(std::move(t_ddkappa));
  }
  return true;
}

void ReferenceLineProvider::ComputePathPointsProfile(
    std::vector<pnc::Vec2d>* points,
    std::vector<double>* headings,
    std::vector<double>* accu_s, 
    std::vector<double>* kappa, 
    std::vector<double>* dkappa, 
    std::vector<double>* ddkappa) {
  constexpr int kThirdOrder = 3;
  int path_point_num = points->size();
  Eigen::VectorXd temp_local_path_x(path_point_num), temp_local_path_y(path_point_num);
  
  int j = 0;
  for (int i = 0; i < path_point_num; ++i) {
    if (i % 1 == 0) {
      temp_local_path_x(j) = points->at(i).x();
      temp_local_path_y(j) = points->at(i).y();
      ++j;
    }
  }

  Eigen::VectorXd local_path_x(j), local_path_y(j);
  for (int i = 0; i < j; ++i) {
    local_path_x(i) = temp_local_path_x(i);
    local_path_y(i) = temp_local_path_y(i);
  }
  
  Eigen::VectorXd coffes(4);
  coffes << 0.01, 0.0001, 0.0, 0.0;
  if (path_point_num > kThirdOrder + 1) {
    coffes = polyfit(local_path_x, local_path_y, kThirdOrder);
  }

  // std::array<double, 4> coffes = pnc::FitPolynomial<3>(*points);
  
  headings->clear();
  accu_s->clear(); 
  kappa->clear(); 
  dkappa->clear(); 
  ddkappa->clear();
  
  double s = 0.0;
  double init_x = local_path_x(0);
  double end_x =local_path_x(j - 1);
  points->clear();

  for (double x = init_x; x <= end_x; x += 0.5) {
    double y = coffes[0] + coffes[1] * x +
        coffes[2] * std::pow(x, 2) +
        coffes[3] * std::pow(x, 3);
    
    if (!points->empty()) {
      s += std::hypot(points->back().x() - x, points->back().y() - y);
    }

    double theta = std::atan(coffes[1] + 2 * coffes[2] * x +
        3 * coffes[3] * std::pow(x, 2));
    double dy = 3 * coffes[3] * x * x + 2 * coffes[2] * x + coffes[1];
    double d2y = 6 * coffes[3] * x + 2 * coffes[2];
    double k = d2y / std::pow((1 + dy * dy), 1.5);

    points->emplace_back(pnc::Vec2d(x, y));
    headings->emplace_back(theta);
    accu_s->emplace_back(s);
    kappa->emplace_back(k);
    dkappa->emplace_back(0.0);
    ddkappa->emplace_back(0.0);
  }
}

Eigen::VectorXd ReferenceLineProvider::polyfit(
    Eigen::VectorXd xvals, Eigen::VectorXd yvals, int order) {
  auto sz = xvals.size();

  assert(sz == yvals.size());
  assert(order >= 1 && order <= sz - 1); 

  Eigen::MatrixXd A(sz, order + 1);

  for (int i = 0; i < sz; i++) {
    A(i, 0) = 1.0;
  }

  for (int j = 0; j < sz; j++) {
    for (int i = 0; i < order; i++) {
      A(j, i + 1) = A(j, i) * xvals(j);
    }
  }

  // auto weights
  Eigen::VectorXd d(sz);
  for (int k = 0; k < sz; k++) {
    d(k) = sz - k;
  }
  Eigen::MatrixXd D_weights(d.asDiagonal());
  A = D_weights * A;
  auto y = D_weights * yvals;
  auto Q = A.householderQr();
  auto result = Q.solve(y);
  return result;
}

}  // namespace pnc_map
}  // namespace deepway
