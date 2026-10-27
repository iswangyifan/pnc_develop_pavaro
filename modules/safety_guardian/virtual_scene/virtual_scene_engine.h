/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_ENGINE_H_
#define SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_ENGINE_H_

#include <cstdint>
#include <string>
#include <vector>

#include "prediction_obstacle.pb.h"
#include "virtual_scene.pb.h"

namespace deepway {
namespace safety_guardian {

struct VirtualSceneEgoInput {
  bool loc_valid = false;
  double timestamp_sec = 0.0;
  double world_x = 0.0;
  double world_y = 0.0;
  double world_heading = 0.0;
  double speed_mps = 0.0;
  bool hazard_on = false;
};

struct VirtualSceneTick {
  bool enabled = false;
  bool running = false;
  int32_t scenario_id = 0;
  std::string scenario_name;
  pnc::PredictionObstacles prediction;
};

class VirtualSceneEngine {
 public:
  bool Init(const VirtualSceneLibrary& library, int32_t active_scenario_id,
            VirtualSceneTrigger::Type trigger, std::string* error_message);
  bool Init(const VirtualSceneLibrary& library, int32_t active_scenario_id,
            VirtualSceneTrigger::Type trigger, double on_time_delay_sec,
            std::string* error_message);
  void Reset();
  void set_active_scenario_id(int32_t scenario_id);
  void set_trigger(VirtualSceneTrigger::Type trigger);
  void set_on_time_delay_sec(double delay_sec);
  int32_t active_scenario_id() const { return active_scenario_id_; }
  VirtualSceneTrigger::Type trigger() const { return trigger_; }
  bool has_scenario() const { return active_scene_ != nullptr; }
  VirtualSceneTick Tick(const VirtualSceneEgoInput& ego);

 private:
  struct LiveAgent {
    VirtualSceneObject config;
    int32_t id = 0;
    double spawn_time_sec = 0.0;
    double spawn_ego_x = 0.0;
    double spawn_ego_y = 0.0;
    double spawn_ego_heading = 0.0;
    double spawn_ego_speed_mps = 0.0;
    double spawn_veh_x = 0.0;
    double spawn_veh_y = 0.0;
    double spawn_heading_offset_rad = 0.0;
    double speed_mps = 0.0;
    uint32_t tracking_times = 0;
    double last_tracking_timestamp_sec = 0.0;
  };

  const VirtualScene* FindScene(int32_t scenario_id) const;
  bool ShouldStart(const VirtualSceneEgoInput& ego) const;
  void Spawn(const VirtualSceneEgoInput& ego);
  void StepAgents(const VirtualSceneEgoInput& ego);
  void FillOutput(const VirtualSceneEgoInput& ego, VirtualSceneTick* tick);
  void AgentPoseInVehicle(const LiveAgent& agent, const VirtualSceneEgoInput& ego,
                          double age_sec, double* veh_x, double* veh_y,
                          double* veh_heading, double* veh_vx,
                          double* veh_vy) const;
  static double ResolveSpeed(const VirtualSceneObject& object, double ego_speed);

  VirtualSceneLibrary library_;
  int32_t active_scenario_id_ = 0;
  VirtualSceneTrigger::Type trigger_ = VirtualSceneTrigger::HAZARD_RISING;
  double on_time_delay_sec_ = 0.0;
  const VirtualScene* active_scene_ = nullptr;
  bool prev_hazard_on_ = false;
  bool running_ = false;
  bool finished_ = false;
  bool has_run_origin_ = false;
  double run_origin_sec_ = 0.0;
  double start_time_sec_ = 0.0;
  bool has_prev_time_ = false;
  double prev_time_sec_ = 0.0;
  std::vector<LiveAgent> agents_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_ENGINE_H_
