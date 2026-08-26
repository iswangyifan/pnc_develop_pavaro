/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/context_build_task.h"

#include "tasks/builders/improved_prediction_obstacle_task.h"
#include "tasks/builders/ego_region_map_task.h"
#include "tasks/builders/ego_safety_envelope_task.h"
#include "tasks/builders/freespace/free_space_task.h"
#include "tasks/builders/processing/occ_process_task.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/builders/primary_driver_model_task.h"
#include "tasks/builders/scene/scene_recognition_task.h"
#include "tasks/builders/world_model_task.h"

namespace deepway {
namespace safety_guardian {

ContextBuildTask::ContextBuildTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "ContextBuildTask";
  pipeline_.AddStep(std::make_shared<WorldModelTask>(injector));
  pipeline_.AddStep(std::make_shared<SceneRecognitionTask>(injector));
  pipeline_.AddStep(std::make_shared<PredictionObstacleProcessTask>(injector));
  pipeline_.AddStep(std::make_shared<OccProcessTask>(injector));
  pipeline_.AddStep(std::make_shared<PrimaryDriverModelTask>(injector));
  pipeline_.AddStep(std::make_shared<EgoRegionMapTask>(injector));
  pipeline_.AddStep(std::make_shared<ImprovedPredictionObstacleTask>(injector));
  pipeline_.AddStep(std::make_shared<FreeSpaceTask>(injector));
  pipeline_.AddStep(std::make_shared<EgoSafetyEnvelopeTask>(injector));
}

bool ContextBuildTask::Init() { return pipeline_.Init(); }

void ContextBuildTask::Reset() { pipeline_.Reset(); }

bool ContextBuildTask::Execute(Frame* frame, GuardianOutput* output) {
  return pipeline_.Run(name_, frame, output);
}

}  // namespace safety_guardian
}  // namespace deepway
