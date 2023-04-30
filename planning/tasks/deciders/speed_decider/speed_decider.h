/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_

#include "planning/tasks/task.h"
#include "common/math/polynomial_x_order.h"

namespace deepway {
namespace planning {

class SpeedDecider : public Decider {
 public:
  SpeedDecider(const pnc::TaskConfig& config, 
               const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* frame) override;
  


 private: 
  enum STLocation {
    ABOVE = 1,
    BELOW = 2,
    CROSS = 3,
  };
  
  ReferenceLineInfo* reference_line_info_;
  Frame* frame_;

  SpeedDecider::STLocation GetSTLocation(const STBoundary& st_boundary,
      pnc::PolynomialXOrder* final_poly);
  
  bool MakeObjectDecision(pnc::PolynomialXOrder* final_poly);

  bool GenerateLonPolynomial(
      std::shared_ptr<pnc::PolynomialXOrder> ptr_final_poly);
  bool UpdateSpeedData(pnc::PolynomialXOrder* final_poly);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
