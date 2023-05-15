/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"

#include "common/logger/logger.h"
#include "common/math/curve_math.h"
#include "common/math/line_segments.h"
#include "pnc_map.pb.h"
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

  int lane_id = hdmap_server->GetNearestLaneId(
      truck_state.tractor_state().x(), truck_state.tractor_state().y(),
      truck_state.tractor_state().heading());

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
    auto lane = hdmap_server->GetLane(current_id);
    auto left_id = hdmap_server->GetLeftId(current_id);
    auto right_id = hdmap_server->GetRightId(current_id);

    // generate refline
    ReferenceLine ref_line;

    ref_line.id_ = std::to_string(current_id);
    ref_line.left_lane_id_ = left_id > 0.0 ? std::to_string(left_id) : "";
    ref_line.right_lane_id_ = right_id > 0.0 ? std::to_string(right_id) : "";
    ref_line.lane_width_ = 3.5;  // m
    // ref_line.left_road_width =
    // ref_line.right_road_width =
    ref_line.min_speed_limit_ = 0.0;   // m/s
    ref_line.max_speed_limit_ = 28.0;  // m/s  (100km/h)
    ref_line.left_lane_marking_type_ =
        pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE;
    ref_line.right_lane_marking_type_ =
        pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE;
    ref_line.accommodation_lane_type_ = pnc::AccommodationLaneType::CAR;
    ref_line.lane_order_ = pnc::LaneOrder(lane_order);

    // path_points
    std::vector<pnc::Vec2d> points;
    auto predecessor_ids = hdmap_server->GetPredecessorIds(current_id);
    if (!predecessor_ids.empty()) {
      auto id = predecessor_ids.front();
      auto pre_lane = hdmap_server->GetLane(id);
      points.insert(points.end(), pre_lane.center_line.begin(),
                    pre_lane.center_line.end());
    }
    points.insert(points.end(), lane.center_line.begin(),
                  lane.center_line.end());
    auto successor_ids = hdmap_server->GetSuccessorIds(current_id);
    if (!successor_ids.empty()) {
      auto id = successor_ids.front();
      auto succ_lane = hdmap_server->GetLane(id);
      points.insert(points.end(), succ_lane.center_line.begin(),
                    succ_lane.center_line.end());
    }

    double s, l;
    pnc::LineSegments line_segments(points);
    line_segments.GetProjection(
        {truck_state.tractor_state().x(), truck_state.tractor_state().y()}, &s,
        &l);

    std::vector<double> t_accu_s = line_segments.GetAccumulatedS();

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
    if (!ComputePathPointsProfile(new_points, &headings, &accu_s, &kappa,
                                  &dkappa, &ddkappa)) {
      AINFO << "ComputePathPointProfile failed";
      return false;
    }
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
      ref_line.path_points_.push_back(std::move(path_point));
    }

    // length_
    ref_line.length_ = accu_s.back();

    // num_of_points_
    ref_line.num_of_points_ = new_points.size();

    // segments_
    for (std::size_t i = 0; i < new_points.size() - 1; i++) {
      ref_line.segments_.emplace_back(new_points[i], new_points[i + 1]);
    }

    // accumulated_s_
    ref_line.accumulated_s_.swap(accu_s);

    // lane_width_section_
    for (const auto& it : accu_s) {
      ref_line.lane_width_section_.emplace_back(it, std::make_pair(1.75, 1.75));
    }

    // road_width_section_
    // lane_marking_type_section_
    // accomodation_lane_type_section_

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
    iter->id_ = std::to_string(index);

    // right_id
    if (iter == reference_lines->begin()) {
      iter->right_lane_id_ = "";
    } else {
      iter->right_lane_id_ = std::to_string(index - 1);
    }

    // left_id
    if (iter == last_iter) {
      iter->left_lane_id_ = "";
    } else {
      iter->left_lane_id_ = std::to_string(index + 1);
    }

    index++;
  }

  return true;
}

bool ReferenceLineProvider::ComputePathPointsProfile(
    const std::vector<pnc::Vec2d>& points, std::vector<double>* headings,
    std::vector<double>* accu_s, std::vector<double>* kappa,
    std::vector<double>* dkappa, std::vector<double>* ddkappa) {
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
    headings->push_back(std::atan2(dxs[i], dys[i]));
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

}  // namespace pnc_map
}  // namespace deepway
