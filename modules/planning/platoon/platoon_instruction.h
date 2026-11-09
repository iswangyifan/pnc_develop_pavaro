/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_PLATOON_INSTRUCTION_H_
#define PLANNING_PLATOON_PLATOON_INSTRUCTION_H_

#include "common/design_pattern/singleton.h"
#include "common/logger.h"
#include "common/frame/frame.h"
#include "perception_obstacle.pb.h"

namespace deepway {
namespace planning {

class PlatoonInstruction {
 public:
  void Update(const pnc::PlatoonState& platoon_state,
              const pnc::LeadVehicles& lead_vehicles,
              const std::shared_ptr<PlanningInternal> internal);

  void UpdateHornRequest(Frame* const frame, const PlanningStatus& planning_status);

  const PlatoonCommand& command() const;

  const bool is_valid() const;

  void modify_safe_following_distance(double safe_distance);

 private:
  struct HornTrackState {
    double first_cutin_ts    = -1.0;
    double first_parallel_ts = -1.0;
    bool   honked_1s         = false;
    bool   honked_6s         = false;
    bool   honked_parallel   = false;
    double last_seen_ts      = -1.0;
  };

  struct ActiveHorn {
    pnc::HornType type;
    double expire_ts;
  };

  const pnc::LeadVehicle* ChooseLeadVehicle(
      const pnc::LeadVehicles& lead_vehicles,
      const pnc::PlatoonState& platoon_state);

  void CleanupExpired(double now);

  void ResetHornState();

  // 合并领队指令喇叭与切入检测喇叭，取优先级较高者（BOTH > AIR/ELECTRIC > OFF）
  static pnc::HornType MergeHorn(pnc::HornType leader, pnc::HornType cutin);

  // 根据障碍物类型返回侧向安全缓冲距离（m）
  static double GetBufferByType(pnc::PerceptionObstacle::Type type);

 private:
  PlatoonCommand command_;
  bool is_valid_ = false;
  std::unordered_map<int32_t, HornTrackState> track_states_;
  std::vector<ActiveHorn> active_horns_;
  bool leader_horn_on_ = false;         // 上一帧领航车是否在鸣笛
  double leader_horn_start_ts_ = -1.0;  // 领航车本次开始鸣笛的时刻
  double v2v_lost_extra_time_headway_ = 0.0;  // V2V 断开加的时距，逐帧渐变
 private:
  PlatoonInstruction() {}
  DECLARE_SINGLETON(PlatoonInstruction)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_PLATOON_INSTRUCTION_H_