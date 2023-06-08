/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_

#include "common/math/polynomial_x_order.h"
#include "planning_task_config.pb.h"
#include "planning/tasks/task.h"

namespace deepway {
namespace planning {

class SpeedDecider : public Task {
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
  SpeedDecider::STLocation GetSTLocation(const STBoundary& st_boundary,
      pnc::PolynomialXOrder* const final_poly);
  
  bool MakeObjectsDecision(pnc::PolynomialXOrder* const final_poly);

  bool GenerateLonPolynomial(pnc::PolynomialXOrder* const ptr_final_poly);

  bool UpdateSpeedData(pnc::PolynomialXOrder* const final_poly);

private:
  SpeedDeciderConfig speed_decider_config_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
