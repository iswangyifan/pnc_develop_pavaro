/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_LANE_PROCESS_LANE_PROCESS_H_
#define PNC_MAP_LANE_PROCESS_LANE_PROCESS_H_

#include "em_lane.pb.h"
#include "truck_state.pb.h"
#include "pnc_map/reference_line.h"
#include <list>
#include <memory>
#include <utility>

namespace deepway {
namespace pnc_map {

class LaneProcess {
 public:
  LaneProcess() = default;
  ~LaneProcess() = default;

  static std::shared_ptr<LaneProcess> GetInstance() {
    static auto instance = std::make_shared<LaneProcess>();
    return instance;
  }

  bool Process(
    const pnc::LaneMark& left_lanemark,
    const pnc::LaneMark& right_lanemark,
    const pnc::LaneInfo& lane_info,
    ReferenceLine* const reference_line);

 private:
  bool ConvertLaneMarkerToPath(
      const pnc::LaneMark& nearest_left_lane,
      const pnc::LaneMark& nearest_right_lane,
      ReferenceLine* const reference_line);

  bool ConvertLaneMarkerPtsToPath(
      const pnc::LaneMark& nearest_left_lane,
      const pnc::LaneMark& nearest_right_lane,
      ReferenceLine* const reference_line);

  bool ConvertSideLaneMarkerToPath(
      const pnc::LaneMark& nearest_left_lane,
      const pnc::LaneMark& nearest_right_lane,
      const pnc::LaneInfo& lane_info,
      ReferenceLine* const reference_line);

  double GetKappa(const double c1, const double c2, 
                  const double c3, const double x);

  double EvaluateCubicPolynomial(
      const double c0, const double c1, 
      const double c2, const double c3, 
      const double x) const;

  bool IsLaneWidthNormal(
      const std::vector<float>& lane_to_lane_width, 
      int* const first_nomal_index);

  bool AddPathPoint(
      const pnc::CubicCurve& lane, 
      const double x, 
      double* const accumulated_s,
      pnc::Path* path,
      pnc::PathPoint* point);

  void ReplaceAbnomalPathPoint(
      const int first_normal_index,
      const pnc::CubicCurve& left_lane,
      const pnc::CubicCurve& right_lane,
      pnc::Path* const path);

  bool ComputePathPointsProfile(const std::vector<pnc::Vec2d>& points,
                                std::vector<double>* const headings,
                                std::vector<double>* const accu_s,
                                std::vector<double>* const kappa,
                                std::vector<double>* const dkappa,
                                std::vector<double>* const ddkappa);

  void NormalizePoints(std::vector<std::pair<double, double>>* xy_points) {
    zero_x_ = xy_points->front().first;
    zero_y_ = xy_points->front().second;
    std::for_each(xy_points->begin(), xy_points->end(),
                  [this](std::pair<double, double>& point) {
                    auto curr_x = point.first;
                    auto curr_y = point.second;
                    std::pair<double, double> xy(curr_x - zero_x_,
                                                 curr_y - zero_y_);
                    point = std::move(xy);
                  });
  }

  void DeNormalizePoints(std::vector<std::pair<double, double>>* xy_points) {
    std::for_each(xy_points->begin(), xy_points->end(),
                  [this](std::pair<double, double>& point) {
                    auto curr_x = point.first;
                    auto curr_y = point.second;
                    std::pair<double, double> xy(curr_x + zero_x_,
                                                 curr_y + zero_y_);
                    point = std::move(xy);
                  });
  }

 private:
  double zero_x_, zero_y_;
};

}  // namespace pnc_map
}  // namespace deepway

#endif // PNC_MAP_LANE_PROCESS_LANE_PROCESS_H_
