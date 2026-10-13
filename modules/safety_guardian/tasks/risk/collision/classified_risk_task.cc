/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/classified_risk_task.h"

#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/front_blind_zone_alarm_task.h"
#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"
#include "tasks/risk/collision/front_vru_collision_alarm_task.h"
#include "tasks/risk/collision/multiple_vru_alarm_task.h"
#include "tasks/risk/collision/potential_cut_in_alarm_task.h"
#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"
#include "tasks/risk/collision/side_merging_alarm_task.h"
#include "tasks/risk/collision/side_squeeze_alarm_task.h"
#include "tasks/risk/collision/side_vru_alarm_task.h"
#include "tasks/risk/collision/vru_abnormal_behavior_alarm_task.h"
#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

namespace deepway {
namespace safety_guardian {

ClassifiedRiskTask::ClassifiedRiskTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "ClassifiedRiskTask";
  pipeline_.AddStep(std::make_shared<FrontVehicleCollisionAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<FrontVruCollisionAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<FrontBlindZoneAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<PotentialCutInAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<SideSqueezeAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<SideMergingAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<SideVruAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<RearFastApproachingAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<MultipleVruAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<VruAbnormalBehaviorAlarmTask>(injector));
  pipeline_.AddStep(std::make_shared<WrongWayVehicleAlarmTask>(injector));
}

bool ClassifiedRiskTask::Init() { return pipeline_.Init(); }

void ClassifiedRiskTask::Reset() { pipeline_.Reset(); }

bool ClassifiedRiskTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  const bool ok = pipeline_.Run(name_, frame, output);
  if (ok) {
    classified_alarm::SuppressSameIdClassifiedHmiAlarms(
        &frame->mutable_safety_codriver_model()->alarms,
        frame->safety_codriver_model().risk_ledger);
  }
  return ok;
}

}  // namespace safety_guardian
}  // namespace deepway
