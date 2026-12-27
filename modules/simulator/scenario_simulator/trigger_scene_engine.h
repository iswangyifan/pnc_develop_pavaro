/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *
 * 目标级圆形触发器场景引擎（合成闭环 v1）。
 * 与 SG 旧 VirtualSceneEngine 的关系：动作运动学共用 virtual_scene_motion，
 * 编排层重写为有状态状态机（待命 → 边沿触发 → 重锚定 → 执行 → 回收/再武装）。
 * 无 circle_trigger 的目标行为与旧引擎一致；输出同为 VirtualSceneTick，
 * 下游发布 / BuildState / 真值记录接入方式不变。SG 旧引擎零改动。
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_TRIGGER_SCENE_ENGINE_H_
#define SIMULATOR_SCENARIO_SIMULATOR_TRIGGER_SCENE_ENGINE_H_

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "virtual_scene/virtual_scene_engine.h"
#include "virtual_scene/virtual_scene_motion.h"

namespace deepway {
namespace simulator {

class TriggerSceneEngine {
 public:
  struct TriggerEvent {
    int32_t object_id = 0;
    double timestamp_sec = 0.0;
    std::string kind;  // fire | spawn | rearm | line_done | segment_done | segment_interrupted
    int segment_index = -1;
  };
  struct AgentStatus {
    int32_t id = 0;
    bool waiting = false;
    bool fired = false;
    bool absent = false;  // SPAWN 模式触发前/再武装后不存在
  };

  bool Init(const safety_guardian::VirtualSceneLibrary& library,
            int32_t active_scenario_id,
            safety_guardian::VirtualSceneTrigger::Type trigger,
            std::string* error_message);
  bool Init(const safety_guardian::VirtualSceneLibrary& library,
            int32_t active_scenario_id,
            safety_guardian::VirtualSceneTrigger::Type trigger,
            double on_time_delay_sec, std::string* error_message);
  void Reset();
  void set_active_scenario_id(int32_t scenario_id);
  void set_trigger(safety_guardian::VirtualSceneTrigger::Type trigger);
  void set_on_time_delay_sec(double delay_sec);
  // 输入定位在后轴，纵向净距使用牵引车车身（不含挂车）的投影边缘。
  void set_ego_geometry(double length, double back_overhang);
  int32_t active_scenario_id() const { return active_scenario_id_; }
  safety_guardian::VirtualSceneTrigger::Type trigger() const { return trigger_; }
  bool has_scenario() const { return active_scene_ != nullptr; }
  safety_guardian::VirtualSceneTick Tick(
      const safety_guardian::VirtualSceneEgoInput& ego);

  // 取走自上次调用以来累积的触发事件（真值/留证用）。
  std::vector<TriggerEvent> TakeEvents();
  // 当前带触发器目标的待命/已触发状态（状态面板用）。
  std::vector<AgentStatus> TriggerStatus() const;

 private:
  using VirtualSceneObject = safety_guardian::VirtualSceneObject;
  using VirtualSceneEgoInput = safety_guardian::VirtualSceneEgoInput;
  using VirtualSceneTick = safety_guardian::VirtualSceneTick;
  using SpawnFramePose = safety_guardian::SpawnFramePose;

  struct LiveAgent {
    VirtualSceneObject config;
    int32_t id = 0;
    double spawn_time_sec = 0.0;
    double scene_ego_x = 0.0;
    double scene_ego_y = 0.0;
    double scene_ego_heading = 0.0;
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
    // 圆形触发器状态
    bool has_trigger = false;
    bool waiting = false;
    bool absent = false;
    bool inside_prev = false;
    bool fired = false;
    double after_consumed_sec = -1.0;  // AFTER 条件已消费的事件时刻
    // P2a 段级状态机
    int seg_index = 0;
    double seg_start_sec = 0.0;
    bool seg_waiting = false;
    double seg_arm_sec = 0.0;
    bool has_interrupt = false;
    double hold_wx = 0.0, hold_wy = 0.0, hold_wh = 0.0;
    double hold_wvx = 0.0, hold_wvy = 0.0;
    safety_guardian::SpawnFramePose seg_start_pose;
    double fixed_center_world_x = 0.0;
    double fixed_center_world_y = 0.0;
    double wait_world_x = 0.0;
    double wait_world_y = 0.0;
    double wait_world_heading = 0.0;
    // 本帧世界位姿缓存（两遍评估用）
    double world_x = 0.0;
    double world_y = 0.0;
    double world_heading = 0.0;
    double world_vx = 0.0;
    double world_vy = 0.0;
  };

  const safety_guardian::VirtualScene* FindScene(int32_t scenario_id) const;
  const VirtualSceneObject* FindObject(int32_t object_id) const;
  bool ValidateTriggers(std::string* error_message) const;
  bool ShouldStart(const VirtualSceneEgoInput& ego) const;
  void Spawn(const VirtualSceneEgoInput& ego);
  void StepAgents(const VirtualSceneEgoInput& ego, bool initial = false);
  void FillOutput(const VirtualSceneEgoInput& ego, VirtualSceneTick* tick);
  void AgentPoseInVehicle(const LiveAgent& agent,
                          const VirtualSceneEgoInput& ego, double age_sec,
                          double* veh_x, double* veh_y, double* veh_heading,
                          double* veh_vx, double* veh_vy) const;
  void WaitWorldPose(const LiveAgent& agent, double age_sec, double* x,
                     double* y, double* heading, double* vx,
                     double* vy) const;
  void AgentWorldPose(const LiveAgent& agent,
                      const VirtualSceneEgoInput& ego, double* x, double* y,
                      double* heading, double* vx, double* vy) const;
  void Reanchor(LiveAgent* agent, const VirtualSceneEgoInput& ego,
                double world_x, double world_y, double world_heading);
  bool EvaluateInside(const LiveAgent& agent,
                      const VirtualSceneEgoInput& ego,
                      const safety_guardian::VirtualSceneCircleTrigger& tr,
                      bool target_level) const;
  // 目标和动作段共用条件求值；仅 AFTER 命中时回写事件时刻。
  bool EvaluateCondition(const LiveAgent& agent,
                         const VirtualSceneEgoInput& ego,
                         const safety_guardian::VirtualSceneCircleTrigger& trigger,
                         bool target_level, double* event_time) const;
  bool EvaluateRelative(const LiveAgent& agent, const VirtualSceneEgoInput& ego,
                        const safety_guardian::VirtualSceneCircleTrigger& trigger) const;
  bool LatestEvent(int32_t object_id, const std::string& kind,
                   double after_sec, double* time,
                   int segment = -1) const;
  void RecordEvent(int32_t object_id, double time_sec, const std::string& kind,
                   int segment = -1);
  // P2a：段启动（世界边界位姿 → 出生帧段初态 + 速度覆盖）
  void StartSegment(LiveAgent* agent, const VirtualSceneEgoInput& ego,
                    double wx, double wy, double wh, double wvx, double wvy,
                    double at_sec);
  void RunningWorldPose(const LiveAgent& agent,
                        const VirtualSceneEgoInput& ego, double age_in_seg,
                        double* x, double* y, double* h, double* vx,
                        double* vy) const;
  void CheckInterrupt(LiveAgent* agent, const VirtualSceneEgoInput& ego);
  // SPAWN 锚点世界位姿（触发时刻解析）；RELATIVE_OBJECT 引用不存在返回 false。
  bool SpawnWorldPose(const LiveAgent& agent,
                      const VirtualSceneEgoInput& ego, double* x, double* y,
                      double* heading) const;
  bool SubjectPosition(const LiveAgent& agent,
                       const VirtualSceneEgoInput& ego,
                       const safety_guardian::VirtualSceneCircleTrigger& tr,
                       double* x, double* y) const;
  bool CenterPosition(const LiveAgent& agent,
                      const safety_guardian::VirtualSceneCircleTrigger& tr,
                      bool target_level, double* x, double* y) const;
  static double ResolveSpeed(const VirtualSceneObject& object,
                             double ego_speed);

  safety_guardian::VirtualSceneLibrary library_;
  int32_t active_scenario_id_ = 0;
  safety_guardian::VirtualSceneTrigger::Type trigger_ =
      safety_guardian::VirtualSceneTrigger::HAZARD_RISING;
  double on_time_delay_sec_ = 0.0;
  double ego_length_ = 7.975;
  double ego_back_overhang_ = 1.454;
  const safety_guardian::VirtualScene* active_scene_ = nullptr;
  bool prev_hazard_on_ = false;
  bool running_ = false;
  bool finished_ = false;
  bool has_run_origin_ = false;
  double run_origin_sec_ = 0.0;
  bool has_prev_time_ = false;
  double prev_time_sec_ = 0.0;
  std::vector<LiveAgent> agents_;
  // 已回收目标的最后世界位置：跟随圆心/主体引用在目标消失后冻结使用。
  std::map<int32_t, std::pair<double, double>> last_positions_;
  std::vector<TriggerEvent> events_;
  // P1 事件历史（本轮运行内不清空直至 Reset/Spawn），AFTER 条件订阅用。
  std::vector<TriggerEvent> history_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_TRIGGER_SCENE_ENGINE_H_
