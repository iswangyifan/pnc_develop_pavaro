/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_REFERENCE_LINE_PROVIDER_H_
#define PNC_MAP_REFERENCE_LINE_PROVIDER_H_

#include <list>
#include <queue>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/QR>

#include "pnc_map/lane_process/lane_process.h"
#include "em_lane.pb.h"
#include "truck_state.pb.h"

namespace deepway {
namespace pnc_map {

class ReferenceLineProvider {
 public:
  ReferenceLineProvider() = default;
  ~ReferenceLineProvider() = default;

  // void UpdateTruckState(const pnc::TruckState& truck_state);

  bool Start() { return false; }

  void Stop() {}

  bool CreateReferenceLines(const pnc::TruckState& truck_state,
                            std::list<ReferenceLine>* reference_lines);

  bool CreateReferenceLines(const std::shared_ptr<pnc::EmLanes>& em_lines,
                            std::list<ReferenceLine>* reference_lines);

 private:
  bool ComputePathPointsProfile(const std::vector<pnc::Vec2d>& points,
                                std::vector<double>* const headings,
                                std::vector<double>* const accu_s,
                                std::vector<double>* const kappa,
                                std::vector<double>* const dkappa,
                                std::vector<double>* const ddkappa);

  void ComputePathPointsProfile(
      std::vector<pnc::Vec2d>* points,
      std::vector<double>* headings,
      std::vector<double>* accu_s, 
      std::vector<double>* kappa, 
      std::vector<double>* dkappa, 
      std::vector<double>* ddkappa);

  Eigen::VectorXd polyfit(
      Eigen::VectorXd xvals, Eigen::VectorXd yvals, int order);

 private:
  pnc::TruckState truck_state_;
  std::list<ReferenceLine> reference_lines_;
  std::queue<std::list<ReferenceLine>> reference_lines_history_;
  int last_ego_lane_id_ = -1;
};

}  // namespace pnc_map
}  // namespace deepway

#endif  // PNC_MAP_REFERENCE_LINE_PROVIDER_H_