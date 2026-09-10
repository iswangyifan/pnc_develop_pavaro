/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"

#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

bool InterpolateEudmState(const EudmTrajectory& traj, const double t,
                          State* const out) {
  const int n = traj.size();
  if (n == 0 || out == nullptr) {
    return false;
  }
  if (t > traj.Get(n - 1).relative_time() + pnc::kMathEpsilon) {
    return false;
  }
  if (t <= traj.Get(0).relative_time()) {
    const auto& p = traj.Get(0);
    *out << p.path_point().x(), p.path_point().y(), p.path_point().theta(),
        p.v();
    return true;
  }

  int hi = 1;
  while (hi < n - 1 && traj.Get(hi).relative_time() < t) {
    ++hi;
  }
  const auto& p0 = traj.Get(hi - 1);
  const auto& p1 = traj.Get(hi);
  const double span = p1.relative_time() - p0.relative_time();
  const double alpha =
      span > pnc::kMathEpsilon
          ? pnc::Clamp((t - p0.relative_time()) / span, 0.0, 1.0)
          : 0.0;
  // 航向按最短弧插值，避免 ±pi 处跳变。
  *out << p0.path_point().x() +
             alpha * (p1.path_point().x() - p0.path_point().x()),
      p0.path_point().y() + alpha * (p1.path_point().y() - p0.path_point().y()),
      pnc::NormalizeAngle(p0.path_point().theta() +
                          alpha * pnc::NormalizeAngle(
                                      p1.path_point().theta() -
                                      p0.path_point().theta())),
      p0.v() + alpha * (p1.v() - p0.v());
  return true;
}

void SampleEudmControl(const EudmTrajectory& traj, const double t_mid,
                       Control* const out) {
  const int n = traj.size();
  int idx = 1;
  while (idx < n - 1 &&
         traj.Get(idx).relative_time() < t_mid - pnc::kMathEpsilon) {
    ++idx;
  }
  *out << traj.Get(idx).a(), traj.Get(idx).delta();
}

bool SampleEudmIsLead(const EudmTrajectory& traj, const double t) {
  const int n = traj.size();
  if (n == 0) {
    return false;
  }
  int idx = 1;
  while (idx < n - 1 && traj.Get(idx).relative_time() < t - pnc::kMathEpsilon) {
    ++idx;
  }
  return traj.Get(idx).is_lead();
}

bool EudmTimeOrigin(const EudmScenario* const scenario, double* const t0) {
  if (scenario == nullptr || t0 == nullptr ||
      scenario->ego_trajectory_size() == 0) {
    return false;
  }
  *t0 = scenario->ego_trajectory(0).relative_time();
  return true;
}

const EudmTrajectory* FindEudmTrajectory(const EudmScenario* const scenario,
                                         const std::string& id,
                                         const double t_end) {
  if (scenario == nullptr) {
    return nullptr;
  }
  for (const auto& key_obstacle : scenario->key_obstacles()) {
    if (key_obstacle.id() != id) {
      continue;
    }
    const auto& traj = key_obstacle.trajectory();
    // 分组失败的障碍物只会留下 1 个种子点，这里一并挡掉。
    if (traj.size() < 2 ||
        traj.Get(traj.size() - 1).relative_time() < t_end - pnc::kMathEpsilon) {
      return nullptr;
    }
    return &traj;
  }
  return nullptr;
}

}  // namespace planning
}  // namespace deepway
