/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_BRAKE_PREFILL_BRAKE_PREFILL_DECIDER_H_
#define PLANNING_COMMON_BRAKE_PREFILL_BRAKE_PREFILL_DECIDER_H_

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/frame/frame.h"
#include "common/reference_line_info/reference_line_info.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {

// 制动预充压：前方可能马上要重刹时请求 EBS 预充压，缩短真正制动时的建压时间。
// 有条件成立就请求，全部不成立后再保持 release_delay 才撤销。
class BrakePrefillDecider {
 public:
  // 触发原因，按位
  enum Reason : uint32_t {
    kRequiredDecel = 1u << 0,     // 前车照现在刹下去，自车要超过阈值的减速度才停得住
    kTtc = 1u << 1,               // 路径上目标 TTC 过小
    kCutIn = 1u << 2,             // MCTO 因切入/挤压/无空间/近停目标退让或刹停
    kPlannedHardBrake = 1u << 3,  // 输出轨迹近期就要重刹
    kFallback = 1u << 4,          // 全拒、兜底刹停或 estop
    kCloseGap = 1u << 5,          // 路径上社会车贴得太近，它一刹自车就得重刹
    kWorstLeadBrake = 1u << 6,    // 路径上社会车若按最不利减速度急刹，自车要重刹
    kReleaseHold = 1u << 7,       // 风险已消失，撤销前的保持期
  };

  // 被动原因：没有刹车迹象、只是有可能；连续请求超过 max_hold 后暂停一段再恢复
  static constexpr uint32_t kPassiveReasons =
      kWorstLeadBrake | kCloseGap | kReleaseHold;

  // frame、drive_info 可为空（本帧没规划完），此时只按轨迹判。
  // 控制直接透传，hnp_controlling 为 false（人工驾驶）时不请求。
  void Process(const Frame* frame, const ReferenceLineInfo* drive_info,
               bool hnp_controlling, ADCTrajectory* trajectory);

 private:
  // 加速度估计，取值同 EUDM
  static constexpr double kAccWindow = 0.8;
  static constexpr double kAccMinSpan = 0.4;
  static constexpr double kAccWarmUp = 1.0;
  static constexpr double kAccJumpSpeed = 0.8;
  static constexpr double kAccStaticSpeed = 1.0;
  static constexpr double kAccMin = -8.0;
  static constexpr double kAccMax = 3.0;
  // 路径上目标：车身离自车路径中心线不超过半车宽加这个余量
  static constexpr double kLateralMargin = 0.3;
  // 前车减速度不到这个值不算在刹车
  static constexpr double kLeadBrakingAcc = 0.3;
  // 前车慢于这个速度按已停算
  static constexpr double kLeadStoppedSpeed = 0.5;

  struct PathPoint {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double s = 0.0;
  };

  // 障碍物加速度估计，同 EUDM EstimateKeyObstacleAcc：窗口内速度最小二乘，
  // 速度台阶按跳变平移旧样本。
  struct AccEstimator {
    std::deque<std::pair<double, double>> samples;  // (测量时刻, 速度)
    double first_time = 0.0;
    double last_raw_v = 0.0;
    double last_acc = 0.0;
    bool has_acc = false;
  };

  // 本帧最危险的路径上目标，只用于日志
  struct WorstTarget {
    std::string id;
    double gap = 0.0;
    double v = 0.0;
    double acc = 0.0;
    double a_req = 0.0;
    double a_worst = 0.0;  // 按最不利急刹算的所需减速度，领航车为 0
    double ttc = 0.0;
  };

  uint32_t CheckInPathObstacles(const Frame& frame,
                                const std::vector<PathPoint>& path,
                                double ego_v, WorstTarget* worst);
  // 单个目标：在自车路径上才按 a_req、TTC、近距判；领航车不判近距
  static uint32_t EvaluateTarget(const Obstacle& obs, double acc,
                                 bool is_leader,
                                 const std::vector<PathPoint>& path,
                                 double ego_v, double* worst_score,
                                 WorstTarget* worst);
  double EstimateAcc(const Obstacle& obstacle, double measure_time);

  static uint32_t CheckPlannedHardBrake(const ADCTrajectory& trajectory);
  static uint32_t CheckMctoRisk(const ReferenceLineInfo& drive_info);
  // 输出轨迹从当前时刻起的路径，不够 min_length 时沿末端航向直线延长
  static std::vector<PathPoint> BuildEgoPath(const ADCTrajectory& trajectory,
                                             double min_length);
  // 点到路径的投影；落在路径两端以外返回 false
  static bool ProjectToPath(const std::vector<PathPoint>& path, double x,
                            double y, double* s, double* l, double* theta);
  // 前车照 lead_acc 刹到停，自车停在其停车点后 stop_margin 处所需的减速度
  static double RequiredDecel(double ego_v, double gap, double lead_v,
                              double lead_acc);
  static double FitSlope(const std::deque<std::pair<double, double>>& samples);

  std::unordered_map<std::string, AccEstimator> estimators_;
  double last_trigger_time_ = -1.0e9;
  uint32_t last_reason_ = 0;
  double request_start_time_ = -1.0;  // 本次连续请求开始时刻，-1 为没在请求
  double pause_until_ = -1.0e9;       // 超过最长保持后被动原因暂停到此刻
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_COMMON_BRAKE_PREFILL_BRAKE_PREFILL_DECIDER_H_
