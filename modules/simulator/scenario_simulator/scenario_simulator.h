/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_H_
#define SIMULATOR_SCENARIO_SIMULATOR_H_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "control_msgs/proto/Control.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"
#include "pavaro/component/component.h"

#include "common/logger.h"
#include "publisher/sim_publisher.h"
#include "server/http_server.h"
#include "sim_control.pb.h"
#include "sim_scenario.pb.h"
#include "world/agent_manager.h"
#include "world/ego_dynamics.h"
#include "world/lane_source.h"
#include "world/world_state.h"
#include "run_recorder.h"
#include "trigger_scene_engine.h"

namespace deepway {
namespace simulator {

// 场景仿真器：在 pavaro 进程内合成 PNC 各模块所需的输入 topic，
// 并订阅 /pnc/control 与 ego 动力学闭环。DAG 中取代 pnc_play_ebag 使用。
class ScenarioSimulator : public apollo::os::computing::Component<> {
 public:
  ScenarioSimulator() = default;
  ~ScenarioSimulator() = default;

  bool Init(const std::string& mode);

 private:
  bool LoadScenario();
  // 按场景配置把 ego 摆到指定车道的指定纵向位置
  void ResetEgo();
  // 同上，但要求调用方已持有 ego_mutex_
  void ResetEgoLocked();
  void ResetScenarioLocked(bool preserve_runtime_lead = true);
  // 生成领航车，要求调用方已持有 ego_mutex_。
  // use_pose 为真时用 (x, y) 指定位置（网页点击放置），否则按 init_gap 摆在自车正前方；
  // cruise_speed <= 0 时取自车当前速度，这样车距不会立刻被拉开。
  // 位置不满足 planning 的领航车有效性判据时返回 false，reason 给出原因。
  bool SpawnLeadLocked(bool use_pose, double x, double y, double cruise_speed,
                       std::string* reason);
  void RemoveLeadLocked();
  // 在自车所在车道前方 distance 米处横一道占满车道宽的矩形，
  // 「前方封路」这种最常见的用法不用一个点一个点去点
  bool AddOccAheadLocked(double distance);

  // 世界步进（100Hz），推进 ego / 领航车 / 障碍物状态
  void OnStep();
  void OnPublish10Hz();
  void OnPublish50Hz();
  void OnPublish100Hz();

  void OnControl(const std::shared_ptr<control_msgs::msg::Control>& msg);
  void OnPlanning(const std::shared_ptr<planning_msgs::msg::Planning>& msg);
  void OnSafetyControl(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);
  void OnSafetyMonitor(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);

  EgoState CopyEgo() const;

  // ---- 网页控制台 ----
  bool StartHttpServer();
  bool OnHttpRequest(const HttpRequest& request, HttpResponse* response);
  bool OnVirtualSceneRequest(const HttpRequest& request, HttpResponse* response);
  void PrepareLibraryBatchCaseLocked(double wall_time);
  void AdvanceLibraryBatchLocked(double wall_time);
  void StopLibraryBatchLocked();
  std::string LibraryBatchStatusLocked() const;
  void BuildMap(SimMap* map) const;
  void BuildState(SimWorldState* state) const;
  // 以下三个拼面板文字，要求调用方已持有 input_mutex_
  std::string BuildPlanningInfoLocked() const;
  std::string BuildControlInfoLocked() const;
  std::string BuildChassisInfo(const EgoState& ego) const;
  // 与 debug_tool 的 PublishSafetyControlOverlayText / PublishSafetyMonitorOverlayText
  // 输出同样的文本，要求调用方已持有 input_mutex_
  std::string BuildSafetyInfoLocked() const;
  std::string BuildSafetyMonitorInfoLocked() const;
  // 编队面板文字：把 planning 判领航车有效性的几个门槛直接算出来显示，
  // 否则编队没进去时只能翻日志猜是哪一条不满足
  std::string BuildPlatoonInfo(const EgoState& ego, const Agent* lead,
                               const PlatoonRuntime& platoon) const;
  void ApplyCommand(const SimCommand& command, SimCommandResponse* result);

 private:
  ScenarioConfig scenario_;
  std::unique_ptr<LaneSource> lane_source_;
  RunRecorder run_recorder_;
  SimPublisher publisher_;
  EgoDynamics dynamics_;
  // 障碍物由 OnStep 写、发布回调读，与 ego 共用 ego_mutex_ 保证同一帧一致
  AgentManager agents_;

  std::shared_ptr<::apollo::os::computing::Subscriber<
      control_msgs::msg::Control>> control_sub_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      planning_msgs::msg::Planning>> planning_sub_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      safety_msgs::msg::SafetyOutput>> safety_control_sub_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      safety_msgs::msg::SafetyOutput>> safety_monitor_sub_;

  // ego 状态由 OnStep 写、各发布回调读；编队状态由控制台写、发布回调读，
  // 与 ego / 障碍物同锁保证同一帧一致
  mutable std::mutex ego_mutex_;
  EgoState ego_;
  PlatoonRuntime platoon_;
  // OCC 多边形与自车同锁：发布回调要在同一帧里读它们
  std::map<int, OccPolygon> occ_polygons_;
  int next_occ_id_ = 1;

  // 控制指令与规划轨迹由回调线程写、OnStep 读
  mutable std::mutex input_mutex_;
  ControlInput control_input_;
  PlanningTrajectory planning_trajectory_;
  // 复位后 perfect 模式短暂保持复位位姿，等 Planning 从新位姿重规划
  double perfect_hold_until_sec_ = 0.0;
  // 原始消息留一份，供面板拼文字信息（对齐 debug_tool 的 overlay）
  planning_msgs::msg::Planning last_planning_;
  control_msgs::msg::Control last_control_;
  safety_msgs::msg::SafetyOutput last_safety_control_;
  safety_msgs::msg::SafetyOutput last_safety_monitor_;
  bool has_planning_ = false;
  bool has_safety_control_ = false;
  bool has_safety_monitor_ = false;

  // 先于 HTTP 服务构造、后于服务析构，保证服务持有这些状态时其生命周期有效。
  std::unique_ptr<TriggerSceneEngine> library_engine_;
  // 触发器事件累积（与 library_engine_ 同锁）；停止/重跑时清空
  std::vector<SimSceneEvent> scene_events_;
  safety_guardian::VirtualSceneTick library_tick_;
  mutable std::mutex library_file_mutex_;
  struct LibraryBatchCase {
    int id = 0;
    std::string name;
    double duration_sec = 0.0;
    double elapsed_sec = 0.0;
    std::string status = "pending";
  };
  struct LibraryBatch {
    bool active = false;
    std::string status = "idle";
    std::string error;
    size_t current = 0;
    double prepare_wall_time = 0.0;
    safety_guardian::VirtualSceneLibrary library;
    std::vector<LibraryBatchCase> cases;
  };
  LibraryBatch library_batch_;  // 与 ego_ / 场景引擎同锁；不依赖网页计时。
  HttpServer http_server_;
  // 自车外形，供网页绘制
  double tractor_length_ = 7.9;
  double tractor_width_ = 2.55;
  double tractor_rear_to_back_ = 1.45;
  double trailer_length_ = 13.0;
  double trailer_width_ = 2.55;

  double start_time_sec_ = 0.0;
  double last_step_sec_ = 0.0;
  std::uint64_t step_count_ = 0;
  bool inited_ = false;

  // 暂停只冻结世界步进，各 topic 仍按墙钟照常发布——停发的话 planning 的
  // CheckInput 会判输入超时，恢复时要重新起步，暂停就没法用来观察一帧了。
  // 与 ego_ 同锁：ApplyCommand 写、OnStep / BuildState 读。
  bool paused_ = false;
  // 只在未暂停时累加，顶栏的「运行」显示的是仿真时间而非墙钟
  double sim_elapsed_sec_ = 0.0;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_H_
