/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "planning_task_config.pb.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/time/time.h"
#include "common/math/math_utils.h"
#include "common/planning_gflags/planning_gflags.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace deepway {
namespace planning {
namespace {

// 航向误差按该时间内引起的横向偏移计价，见 ScheduleWeights
constexpr double kHeadingPreviewTime = 1.5;  // s

// 第 0 步曲率权重超过此值（约 R50 m）才算急弯，后段才按各自位置降低；缓弯和
// 变道中车身下与前视处的曲率差只是参考线噪声。
constexpr double kSharpCurveScale = 20.0;

// 横穿让行找刹停减速度：扫描步长、下限、二分精度，及余量穿透容差。
constexpr double kYieldDecelScanStep = 0.5;  // m/s^2
constexpr double kMinYieldDecel = 0.5;       // m/s^2
constexpr double kYieldDecelTol = 0.05;      // m/s^2
constexpr double kYieldPenTol = 1e-3;        // m

}  // namespace

void AdmmIlqrSolver::Init(const std::shared_ptr<PlanningInternal>& internal,
                          const MultiCandiTrajOptimizerConfig& config) {
  internal_ = internal;
  config_ = config;
  horizon_ = config_.horizon();

  // Resize trajectories
  X_.resize(horizon_ + 1);
  U_.resize(horizon_);
  X_ref_.resize(horizon_ + 1);

  // Resize ADMM variables
  admm_data_.z_x.resize(horizon_ + 1);
  admm_data_.z_u.resize(horizon_);
  admm_data_.lambda_x.resize(horizon_ + 1);
  admm_data_.lambda_u.resize(horizon_);
  admm_data_.sigma = config_.admm_ilqr_solver_config().sigma();

  // Resize Workspace
  A_vec_.resize(horizon_);
  B_vec_.resize(horizon_);
  K_vec_.resize(horizon_);
  d_vec_.resize(horizon_);

  // Resize Derivatives
  lx_.resize(horizon_ + 1);
  lu_.resize(horizon_);
  lxx_.resize(horizon_ + 1);
  luu_.resize(horizon_);
  lux_.resize(horizon_);  // Only needed for N steps

  // Initialize with zeros
  for (auto& x : X_) x.setZero();
  for (auto& u : U_) u.setZero();

  dynamics_.Init(
      config_.time_step(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base());
  cost_func_.Init(config_.trajectory_weights());
  constraints_.Init(config_);
}

double AdmmIlqrSolver::GetFinalCost() const {
  return current_cost_;
}

bool AdmmIlqrSolver::Solve(
    const State& x0, const Control& u_prev_init,
    const std::vector<Control>& U_init,
    const std::vector<State>& reference, Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    std::vector<State>* const opt_X, std::vector<Control>* const opt_U) {
  u_prev_init_ = u_prev_init;
  checked_ = false;
  if (horizon_ == 0) {
    return false;
  }
  double solve_start_time = pnc::Time::WallNowInSeconds();
  ADEBUG << "ADMM-iLQR Solver started for lane: "
         << reference_line_info->path_id();
  ADEBUG << "Initial state: " << x0.transpose();

  // 1. Setup Reference
  if (reference.size() != horizon_ + 1) {
    std::cerr << "Error: Reference trajectory length mismatch!" << std::endl;
    return false;
  }
  X_ref_ = reference;
  // 起点是固定边界条件，道路恢复预算按真实规划起点计算，不用种子首点。
  X_ref_[0] = x0;

  ScheduleWeights(x0(3), reference_line_info);

  // 2. Initialization (Cold/Warm Start)
  if (config_.admm_ilqr_solver_config().enable_warm_start() &&
      U_init.size() == horizon_) {
    U_ = U_init;
  } else {
    U_.assign(horizon_, Control::Zero());
  }

  // 转角速率在前推中限幅：ADMM 对控制量的罚参数比转角权重小几个量级，靠投影
  // 无法生效。
  X_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    U_[k] = ClampStep(k, U_[k], U_, X_[k](3));
    X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
  }

  // Initialize ADMM variables. σ 每次求解都复位，自适应放大不跨候选累积。
  admm_data_.sigma = config_.admm_ilqr_solver_config().sigma();
  admm_data_.z_u = U_;
  for (int i = 0; i <= horizon_; ++i) {
    admm_data_.z_x[i] = X_[i];
  }
  for (auto& l : admm_data_.lambda_x) l.setZero();
  for (auto& l : admm_data_.lambda_u) l.setZero();

  PreparePrevPath(frame, x0);
  UpdateAnchors();
  ADEBUG << "Lane " << reference_line_info->path_id()
         << ", consistency anchors: "
         << std::count_if(anchors_.begin(), anchors_.end(),
                          [](const LateralAnchor& a) { return a.ratio > 0.0; });

  cost_func_.ComputeTotalCost(X_, X_ref_, U_, u_prev_init_, admm_data_,
                              horizon_, anchors_, &current_cost_);

  constraints_.CollectObstacles(frame, reference_line_info, X_ref_);
  // 碰撞多边形和每步安全半平面按 X_ref 建一次，ADMM 内不变：迭代中重新线性化
  // 会产生极限环（设计文档 §4.3）。
  constraints_.BuildStepConstraints(frame, reference_line_info, X_ref_);
  // 种子贴向挤压车或压着硬边界时先整形再跟踪，热启动和代价按新种子重算
  if (constraints_.ShapeReference(&X_ref_)) {
    constraints_.UpdateHardBoundaryPlanes(X_ref_);
    RolloutTowardReference(U_init);
    admm_data_.z_u = U_;
    for (int i = 0; i <= horizon_; ++i) {
      admm_data_.z_x[i] = X_[i];
    }
    UpdateAnchors();
    cost_func_.ComputeTotalCost(X_, X_ref_, U_, u_prev_init_, admm_data_,
                                horizon_, anchors_, &current_cost_);
  }

  if (!constraints_.stop_ids().empty()) {
    SolveCrossingYield(x0, U_init, reference_line_info->path_id());
    if (opt_X) {
      *opt_X = X_;
    }
    if (opt_U) {
      *opt_U = U_;
    }
    return true;
  }

  int max_admm_iter = config_.admm_ilqr_solver_config().max_admm_iter();
  int max_ilqr_iter = config_.admm_ilqr_solver_config().max_ilqr_iter();
  int total_admm_iter = 0;
  // 过松弛因子，收敛区间 (0, 2)：1.0 为标准 ADMM，1.5~1.8 加速。
  double alpha_or = config_.admm_ilqr_solver_config().alpha_or();
  if (alpha_or <= 0.0 || alpha_or >= 2.0) {
    AWARN << "alpha_or out of valid range (0, 2), got " << alpha_or
          << ", falling back to 1.0";
    alpha_or = 1.0;
  }
  std::vector<State> X_hat(horizon_ + 1);
  std::vector<Control> U_hat(horizon_);
  std::vector<double> step_wall;
  std::vector<double> prev_step_wall;
  int wall_stall = 0;
  double prev_road = std::numeric_limits<double>::infinity();
  int road_stall = 0;
  // 硬边界前几轮按当前轨迹重建，以跟随减速和横移；之后固定，避免约束反复变化
  // 导致不收敛。
  constexpr int kHardRebuildIters = 10;
  for (int iter_admm = 0; iter_admm < max_admm_iter; ++iter_admm) {
    // --- Step 1: iLQR Optimization (Primal Update x, u) ---
    for (int iter_ilqr = 0; iter_ilqr < max_ilqr_iter; ++iter_ilqr) {
      double prev_cost = current_cost_;
      std::vector<Control> prev_U = U_;

      // 在当前 X, U 处线性化动力学并做代价二次近似
      UpdateAnchors();
      for (int k = 0; k < horizon_; ++k) {
        dynamics_.GetLinearization(X_[k], U_[k], &A_vec_[k], &B_vec_[k]);
        Control u_prev = (k == 0) ? u_prev_init_ : U_[k - 1];
        StepAdmmData step_admm_data(admm_data_.sigma, admm_data_.z_x[k],
                                    admm_data_.z_u[k], admm_data_.lambda_x[k],
                                    admm_data_.lambda_u[k]);
        cost_func_.ComputeDerivatives(k, X_[k], X_ref_[k], U_[k], u_prev,
                                      step_admm_data, AnchorAt(k), &lx_[k],
                                      &lu_[k], &lxx_[k], &luu_[k], &lux_[k]);
      }
      StepAdmmData step_admm_data(
          admm_data_.sigma, admm_data_.z_x[horizon_], Control::Zero(),
          admm_data_.lambda_x[horizon_], Control::Zero());
      cost_func_.ComputeTerminalDerivatives(X_[horizon_], X_ref_[horizon_],
                                            step_admm_data, &lx_[horizon_],
                                            &lxx_[horizon_]);

      if (!BackwardPass()) {
        AERROR << "Backward pass failed.";
        return false;
      }

      if (!ForwardPass()) {
        AWARN << "Forward pass failed to decrease cost.";
        break;
      }

      double cost_change = std::abs(current_cost_ - prev_cost);
      double u_change = 0.0;
      for (int k = 0; k < horizon_; ++k) {
        u_change += (U_[k] - prev_U[k]).norm();
      }

      if (cost_change < config_.admm_ilqr_solver_config().ilqr_tol() &&
          u_change < config_.admm_ilqr_solver_config().ilqr_tol()) {
        break;
      }
    }

    // --- Step 2: Over-relaxation + Projection (Primal Update z) ---
    // x_hat = alpha * x + (1 - alpha) * z^k，须在投影覆盖 z 之前取。
    if (std::abs(alpha_or - 1.0) < 1e-9) {
      X_hat = X_;
      U_hat = U_;
    } else {
      const std::vector<State>& z_x_old = admm_data_.z_x;
      const std::vector<Control>& z_u_old = admm_data_.z_u;
      for (int k = 0; k <= horizon_; ++k) {
        X_hat[k] = alpha_or * X_[k] + (1.0 - alpha_or) * z_x_old[k];
      }
      X_hat[0] = X_[0];  // 初始状态是硬边界条件，不参与松弛
      for (int k = 0; k < horizon_; ++k) {
        U_hat[k] = alpha_or * U_[k] + (1.0 - alpha_or) * z_u_old[k];
      }
    }
    if (!UpdateProjection(X_hat, U_hat)) {
      AERROR << "Constraints projection failed.";
      return false;
    }

    // --- Step 3: Multiplier Update (Dual Ascent) ---
    // 用 x_hat 而非 x_，与松弛后的 z-update 保持一致，否则 λ 会漂移。
    UpdateMultipliers(X_hat, U_hat);
    if (iter_admm < kHardRebuildIters) {
      constraints_.UpdateHardBoundaryPlanes(X_);
    }

    // --- Step 4: Convergence Check ---
    // 原始残差 ||x - z||，按步取均值，使 tol_admm 与 horizon 无关。
    double primal_res_u = 0.0;
    double primal_res_x = 0.0;
    // 位置分量另取各步最大值，仅作诊断输出（均值会稀释掉局部违反）。
    double max_xy_res = 0.0;
    int max_xy_k = -1;
    for (int k = 0; k <= horizon_; ++k) {
      if (k < horizon_) {
        primal_res_u += (U_[k] - admm_data_.z_u[k]).norm();
      }
      primal_res_x += (X_[k] - admm_data_.z_x[k]).norm();
      const double d = (X_[k] - admm_data_.z_x[k]).head<2>().norm();
      if (d > max_xy_res) {
        max_xy_res = d;
        max_xy_k = k;
      }
    }
    primal_res_u /= static_cast<double>(horizon_);
    primal_res_x /= static_cast<double>(horizon_ + 1);

    double primal_res = primal_res_u + primal_res_x;

    if (!std::isfinite(primal_res)) {
      AWARN << "ADMM primal residual is invalid (nan/inf). "
            << "iter: " << total_admm_iter
            << ", primal_res_u: " << primal_res_u
            << ", primal_res_x: " << primal_res_x
            << ", Final Cost: " << current_cost_<< ", Solve Time: "
             << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000 << " ms";
      primal_res = std::numeric_limits<double>::infinity();
      return false;
    }

    total_admm_iter = iter_admm + 1;
    // 均值残差只说明迭代停滞，可行性看越墙量，连续多轮无进展也停止。穿透含完整
    // 余量且墙会封顶、退让，降不到 0，只在下面两条日志里现算。
    constexpr double kWallTol = 0.01;  // m
    constexpr double kPenProgressTol = 0.01;
    constexpr int kPenStallIters = 3;
    const double wall = constraints_.MaxWallViolation(X_, &step_wall);
    double wall_progress = std::numeric_limits<double>::infinity();
    if (prev_step_wall.size() == step_wall.size()) {
      wall_progress = 0.0;
      for (size_t k = 0; k < step_wall.size(); ++k) {
        wall_progress =
            std::max(wall_progress, prev_step_wall[k] - step_wall[k]);
      }
    }
    wall_stall = wall_progress < kPenProgressTol ? wall_stall + 1 : 0;
    prev_step_wall.swap(step_wall);

    // 越墙停滞时放大罚参数，λ 为缩放形式需同比例放大；上限受线性化有效范围限制，
    // 默认关闭。
    constexpr double kSigmaGrowth = 2.0;
    constexpr double kSigmaMax = 200.0;
    if (config_.admm_ilqr_solver_config().enable_adjust_sigma() &&
        wall > kWallTol && wall_stall >= 1 && admm_data_.sigma < kSigmaMax) {
      const double grow =
          std::min(kSigmaGrowth, kSigmaMax / admm_data_.sigma);
      admm_data_.sigma *= grow;
      for (auto& l : admm_data_.lambda_x) l *= grow;
      for (auto& l : admm_data_.lambda_u) l *= grow;
      wall_stall = 0;  // 给新的 σ 重新计停滞
    }

    const bool wall_ok = wall <= kWallTol || wall_stall >= kPenStallIters;

    constexpr double kRoadExcessTol = 0.1;  // m
    // 硬边界远端只约束不拒，但收敛要看全程。
    const ConstraintProjection::RoadCheck road_check =
        constraints_.CheckRoadViolation(X_);
    const double road = std::max(road_check.excess, road_check.hard);
    road_stall = (prev_road - road) < kPenProgressTol ? road_stall + 1 : 0;
    prev_road = road;
    const bool road_ok = !std::isfinite(road) || road <= kRoadExcessTol ||
                         road_stall >= kPenStallIters;

    if (primal_res < config_.admm_ilqr_solver_config().tol_admm() && wall_ok &&
        road_ok) {
      ADEBUG << "Lane " << reference_line_info->path_id()
             << ", ADMM converged in " << total_admm_iter
             << " iterations, Primal Residual: " << primal_res
             << ", max xy: " << max_xy_res << "@" << max_xy_k
             << ", pen: " << constraints_.MaxPenetration(X_)
             << ", wall: " << wall << ", road: " << road
             << ", sigma: " << admm_data_.sigma
             << ", Final Cost: " << current_cost_ << ", Solve Time: "
             << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000
             << " ms";
      break;
    }
    if (iter_admm == max_admm_iter - 1) {
      AWARN << "Lane " << reference_line_info->path_id()
            << ", ADMM reached maximum iterations: " << max_admm_iter
            << ", Primal Residual: " << primal_res
            << ", max xy: " << max_xy_res << "@" << max_xy_k
            << ", pen: " << constraints_.MaxPenetration(X_)
            << ", wall: " << wall << ", road: " << road
            << ", sigma: " << admm_data_.sigma
            << ", Final Cost: " << current_cost_ << ", Solve Time: "
            << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000
            << " ms";
    }
  }

  // ADMM 约束只作用于 z，X_/U_ 未收敛时可能越界：发布前限幅并重新前推，使输出
  // 满足控制约束且与动力学一致，出口检查也基于此。
  for (int k = 0; k < horizon_; ++k) {
    U_[k] = ClampStep(k, U_[k], U_, X_[k](3));
    X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
  }
  checked_ = true;
  if (FLAGS_enable_mcto_debug_print) {
    // Published controls after clamping, every 1 s
    for (int k = 0; k < horizon_; k += 10) {
      AINFO << "[MCTO_DBG] out lane=" << reference_line_info->path_id() << " k=" << k
            << " v=" << X_[k](3) << " steer=" << U_[k](1) << " acc=" << U_[k](0)
            << " steer0=" << u_prev_init_(1);
    }
  }

  // 前推后按 X 复核横向边界。仅越出路沿才拒绝，车道限制是偏好：跟车变道压线
  // 属正常。
  const ConstraintProjection::RoadCheck road =
      constraints_.CheckRoadViolation(X_, true);
  if (road.rejected || road.lane_exceeded) {
    AWARN << "Lane " << reference_line_info->path_id()
          << ", road=" << road.road << "m, excess=" << road.excess
          << "m, hard=" << road.hard << "m, lane=" << road.lane
          << "m, avoid=" << road.avoid
          << "m (heading_extra=" << road.heading_extra << "m, narrow_steps="
          << constraints_.road_too_narrow_steps() << ", dropped lane@"
          << constraints_.lane_dropped_step() << " road@"
          << constraints_.road_dropped_step() << ") @step "
          << road.worst_step << ": corridor=" << road.worst_width
          << "m, seed_out=" << road.worst_seed << "m, psi="
          << road.worst_psi * 180.0 / M_PI << "deg"
          << (road.rejected ? " -- REJECTED" : "");
  }
  if (road.rejected) {
    return false;
  }
  // 种子出界导致边界停用，说明领航车路径离开了本车道或本条路；从第 1 步停用
  // 即整条横向约束失效。
  if (constraints_.lane_dropped_step() >= 0 ||
      constraints_.road_dropped_step() >= 0 ||
      constraints_.bound_missing_steps() > 0) {
    ADEBUG << "Lane " << reference_line_info->path_id()
           << ", lateral bound dropped: lane@"
           << constraints_.lane_dropped_step() << " road@"
           << constraints_.road_dropped_step()
           << ", missing=" << constraints_.bound_missing_steps();
  }

  // 判拒只看车身实际间隙：完整多边形含跟车距离和舒适余量，作判据会使安全阈值
  // 随舒适参数变化。
  const ConstraintProjection::PenetrationCheck pen =
      constraints_.CheckOutputPenetration(X_);
  if (!std::isfinite(pen.body)) {
    AWARN << "Lane " << reference_line_info->path_id()
          << ", output penetration check got malformed data -- REJECTED";
    return false;
  }
  if (pen.full > 1e-3) {
    AWARN << "Lane " << reference_line_info->path_id()
          << ", ADMM finished with penetration " << pen.full << "m (hard "
          << pen.body << "m) in " << total_admm_iter
          << " iters, sigma=" << admm_data_.sigma << ", infeasible_steps="
          << constraints_.infeasible_steps() << "/"
          << constraints_.worst_infeasibility() << "m, narrow_steps="
          << constraints_.road_too_narrow_steps()
          << (pen.rejected ? " -- REJECTED" : "");
  }
  if (pen.rejected) {
    return false;
  }

  if (opt_X) {
    *opt_X = X_;
  }
  if (opt_U) {
    *opt_U = U_;
  }

  return true;
}

void AdmmIlqrSolver::SolveCrossingYield(const State& x0,
                                        const std::vector<Control>& U_init,
                                        const std::string& lane_id) {
  // 可行：车身不撞，且离横穿目标留足余量。停住以后的步验收不查。
  const auto feasible = [this]() {
    const ConstraintProjection::PenetrationCheck pen =
        constraints_.CheckOutputPenetration(X_);
    return !pen.rejected && pen.stop_full <= kYieldPenTol;
  };
  std::string ids;
  for (const auto& id : constraints_.stop_ids()) {
    ids += (ids.empty() ? "" : ",") + id;
  }

  if (static_cast<int>(U_init.size()) == horizon_) {
    X_[0] = x0;
    for (int k = 0; k < horizon_; ++k) {
      U_[k] = ClampStep(k, U_init[k], U_, X_[k](3));
      X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
    }
    if (feasible()) {
      ADEBUG << "Lane " << lane_id << ", crossing obst " << ids
             << ": eudm seed is clear, taken";
      return;
    }
  }

  // 找刚好停在其前方的最小减速度：从最大值往下扫，某档不可行即停止，再小可能
  // 是抢在它前面通过，不属于让行。
  const double decel_max = -constraints_.acc_min();
  double decel = decel_max;
  BrakeAlongSeed(x0, U_init, decel_max);
  if (feasible()) {
    double fail = -1.0;
    for (double a = decel_max - kYieldDecelScanStep; a >= kMinYieldDecel;
         a -= kYieldDecelScanStep) {
      BrakeAlongSeed(x0, U_init, a);
      if (!feasible()) {
        fail = a;
        break;
      }
      decel = a;
    }
    if (fail > 0.0) {
      double lo = fail;
      while (decel - lo > kYieldDecelTol) {
        const double mid = 0.5 * (lo + decel);
        BrakeAlongSeed(x0, U_init, mid);
        if (feasible()) {
          decel = mid;
        } else {
          lo = mid;
        }
      }
    }
  }
  BrakeAlongSeed(x0, U_init, decel);
  const ConstraintProjection::PenetrationCheck pen =
      constraints_.CheckOutputPenetration(X_);
  const double travel = (X_[horizon_].head<2>() - x0.head<2>()).norm();
  if (pen.rejected || pen.stop_full > kYieldPenTol) {
    AWARN << "Lane " << lane_id << ", crossing obst " << ids
          << ": eudm seed collides, even max braking " << decel
          << "m/s2 still hits (hard " << pen.body << "m, margin "
          << pen.stop_full << "m), output it anyway, travel=" << travel
          << "m";
    return;
  }
  ADEBUG << "Lane " << lane_id << ", crossing obst " << ids
         << ": eudm seed collides, brake at " << decel
         << "m/s2, travel=" << travel << "m, v_end=" << X_[horizon_](3);
}

void AdmmIlqrSolver::BrakeAlongSeed(const State& x0,
                                    const std::vector<Control>& U_seed,
                                    const double decel) {
  // 转角按弧长取种子在同一位置的值，车速改变时路径形状不变
  std::vector<double> seed_s(horizon_ + 1, 0.0);
  for (int j = 1; j <= horizon_; ++j) {
    seed_s[j] = seed_s[j - 1] +
                (X_ref_[j].head<2>() - X_ref_[j - 1].head<2>()).norm();
  }
  const bool has_seed = static_cast<int>(U_seed.size()) == horizon_;
  const double dt = config_.time_step();
  X_[0] = x0;
  double s = 0.0;
  int j = 0;
  // 减速度从起点加速度按 jerk 限制逐步增大，不在第一步直接跳到 decel
  double a = std::max(u_prev_init_(0), -decel);
  for (int k = 0; k < horizon_; ++k) {
    while (j + 1 < horizon_ && seed_s[j + 1] <= s) {
      ++j;
    }
    const double v = X_[k](3);
    a = std::max(a + constraints_.brake_jerk() * dt, -decel);
    Control u;
    // 最后一步只减到 0，发布的加速度不超过实际速度变化
    u << std::max(a, -v / dt), has_seed ? U_seed[j](1) : u_prev_init_(1);
    U_[k] = ClampStep(k, u, U_, v);
    X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
    s += (X_[k + 1].head<2>() - X_[k].head<2>()).norm();
  }
}

void AdmmIlqrSolver::RolloutTowardReference(
    const std::vector<Control>& U_seed) {
  constexpr int kPreviewSteps = 20;
  const double dt = config_.time_step();
  const double wheel_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const bool has_seed = static_cast<int>(U_seed.size()) == horizon_;
  for (int k = 0; k < horizon_; ++k) {
    const int j = std::min(k + kPreviewSteps, horizon_);
    const Position d = X_ref_[j].head<2>() - X_[k].head<2>();
    // 在预瞄时间内把航向转向预瞄点。
    const double yaw_rate =
        pnc::AngleDiff(X_[k](2), std::atan2(d(1), d(0))) /
        (std::max(1, j - k) * dt);
    const double v = std::max(X_[k](3), 1.0);
    Control u;
    u << (has_seed ? U_seed[k](0) : 0.0), std::atan(yaw_rate * wheel_base / v);
    U_[k] = ClampStep(k, u, U_, X_[k](3));
    X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
  }
}

void AdmmIlqrSolver::PreparePrevPath(Frame* const frame, const State& x0) {
  // 正常拼接时起点在上一帧轨迹上；偏离较远说明未跟随该轨迹，不再约束
  constexpr double kMaxStartOffset = 0.5;  // m
  prev_path_.clear();
  prev_kappa_.clear();
  anchors_.clear();
  const auto& weights = config_.trajectory_weights();
  if (!use_consistency_ || weights.consistency() <= 0.0 ||
      weights.consistency_time() <= 0.0 || frame == nullptr ||
      frame->is_replan() || internal_ == nullptr) {
    return;
  }
  const auto& prev = internal_->publishable_trajectory();
  if (prev.size() < 2) {
    return;
  }
  const pnc::Vec2d start(x0(0), x0(1));
  size_t start_seg = 0;
  double start_dist = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < prev.size(); ++i) {
    const pnc::Vec2d a(prev[i].path_point().x(), prev[i].path_point().y());
    const pnc::Vec2d ab =
        pnc::Vec2d(prev[i + 1].path_point().x(), prev[i + 1].path_point().y()) -
        a;
    const double len_sq = ab.LengthSquare();
    const double t =
        len_sq > 1e-6 ? pnc::Clamp((start - a).InnerProd(ab) / len_sq, 0.0, 1.0)
                      : 0.0;
    const double dist = (start - (a + ab * t)).Length();
    if (dist < start_dist) {
      start_dist = dist;
      start_seg = i;
    }
  }
  if (start_dist > kMaxStartOffset) {
    return;
  }
  for (size_t i = start_seg; i < prev.size(); ++i) {
    prev_path_.emplace_back(prev[i].path_point().x(), prev[i].path_point().y());
    prev_kappa_.push_back(prev[i].path_point().kappa());
  }
}

void AdmmIlqrSolver::UpdateAnchors() {
  if (prev_path_.size() < 2) {
    anchors_.clear();
    return;
  }
  anchors_.assign(horizon_ + 1, LateralAnchor());
  const auto& weights = config_.trajectory_weights();
  const double dt = config_.time_step();
  const double wheel_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  // 两条轨迹都朝前走，线段下标单调推进；走出上一帧轨迹末端的步不管。
  size_t seg = 0;
  for (int k = 1; k <= horizon_; ++k) {
    const double ratio =
        weights.consistency() * (1.0 - k * dt / weights.consistency_time());
    if (ratio <= 0.0) {
      break;
    }
    const pnc::Vec2d p(X_[k](0), X_[k](1));
    bool found = false;
    while (seg + 1 < prev_path_.size()) {
      const pnc::Vec2d& a = prev_path_[seg];
      const pnc::Vec2d ab = prev_path_[seg + 1] - a;
      const double len_sq = ab.LengthSquare();
      const double proj = (p - a).InnerProd(ab);
      if (len_sq < 1e-6 || proj > len_sq) {
        ++seg;
        continue;
      }
      const double len = std::sqrt(len_sq);
      const double t = std::max(proj / len_sq, 0.0);
      const double kappa =
          prev_kappa_[seg] + t * (prev_kappa_[seg + 1] - prev_kappa_[seg]);
      LateralAnchor& anchor = anchors_[k];
      anchor.x = a.x();
      anchor.y = a.y();
      anchor.nx = -ab.y() / len;
      anchor.ny = ab.x() / len;
      anchor.steer = std::atan(kappa * wheel_base);
      anchor.ratio = ratio;
      found = true;
      break;
    }
    if (!found) {
      break;
    }
  }
}

bool AdmmIlqrSolver::BackwardPass() {
  // Initialize Value Function derivatives at terminal step
  GradientX Vx = lx_[horizon_];
  HessianXX Vxx = lxx_[horizon_];

  double reg_mu = 1e-6;  // Regularization for numerical stability

  for (int k = horizon_ - 1; k >= 0; --k) {
    // Qx = lx + A' * Vx
    GradientX Qx = lx_[k] + A_vec_[k].transpose() * Vx;
    // Qu = lu + B' * Vx
    GradientU Qu = lu_[k] + B_vec_[k].transpose() * Vx;

    // Qxx = lxx + A' * Vxx * A
    HessianXX Qxx = lxx_[k] + A_vec_[k].transpose() * Vxx * A_vec_[k];
    // Quu = luu + B' * Vxx * B
    HessianUU Quu = luu_[k] + B_vec_[k].transpose() * Vxx * B_vec_[k];
    // Qux = lux + B' * Vxx * A
    HessianUX Qux = lux_[k] + B_vec_[k].transpose() * Vxx * A_vec_[k];

    // LLT 兼作正定性检查；非正定时把特征值提升到 reg_mu 再分解。
    Eigen::LLT<HessianUU> lltOfQuu(Quu);
    if (lltOfQuu.info() == Eigen::NumericalIssue) {
      Eigen::SelfAdjointEigenSolver<HessianUU> es(Quu);
      Quu = es.eigenvectors() *
            es.eigenvalues().cwiseMax(reg_mu).asDiagonal() *
            es.eigenvectors().transpose();
      lltOfQuu.compute(Quu);
    }

    // K = -Quu^-1 * Qux
    K_vec_[k] = -lltOfQuu.solve(Qux);
    // d = -Quu^-1 * Qu
    d_vec_[k] = -lltOfQuu.solve(Qu);

    // 转角越过本步上下限（速率按名义上一步算）时固定在边界、反馈清零，加速度在此
    // 条件下重解，使反推与前推截断一致。加速度仍只在前推中截断。
    Control lo;
    Control hi;
    StepBounds(k, U_, X_[k](3), &lo, &hi);
    const double d_lo = std::min(lo(1) - U_[k](1), 0.0);
    const double d_hi = std::max(hi(1) - U_[k](1), 0.0);
    if (d_vec_[k](1) < d_lo || d_vec_[k](1) > d_hi) {
      const double d_steer = d_vec_[k](1) > d_hi ? d_hi : d_lo;
      d_vec_[k](1) = d_steer;
      d_vec_[k](0) = -(Qu(0) + Quu(0, 1) * d_steer) / Quu(0, 0);
      K_vec_[k].row(1).setZero();
      K_vec_[k].row(0) = -Qux.row(0) / Quu(0, 0);
    }

    // K、d 不是无约束解时也成立的一般形式；无约束时化简为 Qx - K'Quu d。
    Vx = Qx + K_vec_[k].transpose() * (Quu * d_vec_[k] + Qu) +
         Qux.transpose() * d_vec_[k];
    Vxx = Qxx + K_vec_[k].transpose() * (Quu * K_vec_[k] + Qux) +
          Qux.transpose() * K_vec_[k];

    // Ensure symmetry
    Vxx = 0.5 * (Vxx + Vxx.transpose());
  }

  return true;
}

bool AdmmIlqrSolver::ForwardPass() {
  // Line search
  double alpha = 1.0;
  double min_alpha = 1e-1;
  std::vector<State> X_new(horizon_ + 1);
  std::vector<Control> U_new(horizon_);

  double cost_old = 0.0;
  if (!cost_func_.ComputeTotalCost(X_, X_ref_, U_, u_prev_init_, admm_data_,
                                   horizon_, anchors_, &cost_old)) {
    return false;
  }

  double cost_new = 0.0;
  bool line_search_success = false;

  while (alpha > min_alpha) {
    X_new[0] = X_[0];

    for (int k = 0; k < horizon_; ++k) {
      // Control law: u = u_bar + d + K * (x - x_bar)
      Control delta_u = alpha * d_vec_[k] + K_vec_[k] * (X_new[k] - X_[k]);
      U_new[k] = ClampStep(k, U_[k] + delta_u, U_new, X_new[k](3));

      // Simulate
      X_new[k + 1] = dynamics_.Step(X_new[k], U_new[k]);
    }
    if (!cost_func_.ComputeTotalCost(X_new, X_ref_, U_new, u_prev_init_,
                                     admm_data_, horizon_, anchors_,
                                     &cost_new)) {
      return false;
    }
    if (cost_new < cost_old * 1.05) {
      current_cost_ = cost_new;
      line_search_success = true;
      break;
    } else {
      alpha *= 0.5;
    }
  }

  if (!line_search_success) {
    AWARN << "Forward pass line search failed to decrease cost."
          << " cost_old: " << cost_old << ", best cost_new: " << cost_new
          << ", min_alpha: " << min_alpha;
    return false;
  }

  // Update trajectories
  X_ = X_new;
  U_ = U_new;

  return true;
}

void AdmmIlqrSolver::StepBounds(int k, const std::vector<Control>& U, double v,
                                Control* const lo, Control* const hi) const {
  // 第 0 步转角与发布轨迹第 0 点（规划起点曲率）一致，速率从第 1 步起限制，
  // 避免首个 0.1 s 内曲率连跳两步。
  if (k == 0) {
    constraints_.ControlBounds(u_prev_init_, v, lo, hi);
    const double steer = pnc::Clamp(u_prev_init_(1), (*lo)(1), (*hi)(1));
    (*lo)(1) = steer;
    (*hi)(1) = steer;
    return;
  }
  constraints_.ControlBounds(U[k - 1], v, lo, hi);
}

Control AdmmIlqrSolver::ClampStep(int k, Control u,
                                  const std::vector<Control>& U,
                                  double v) const {
  Control lo;
  Control hi;
  StepBounds(k, U, v, &lo, &hi);
  return u.cwiseMax(lo).cwiseMin(hi);
}

bool AdmmIlqrSolver::UpdateProjection(const std::vector<State>& X_hat,
                                      const std::vector<Control>& U_hat) {
  // z-update with the over-relaxed primal iterate x_hat in place of x.

  // Control Projection
  bool ret = constraints_.ProjectControl(U_hat, &admm_data_);
  if (!ret) {
    AERROR << "Control projection failed.";
    return false;
  }

  // State Projection
  ret = constraints_.ProjectState(X_hat, X_ref_, &admm_data_);
  if (!ret) {
    AERROR << "State projection failed.";
    return false;
  }

  return true;
}

void AdmmIlqrSolver::UpdateMultipliers(const std::vector<State>& X_hat,
                                       const std::vector<Control>& U_hat) {
  double sigma = admm_data_.sigma;
  // λ += σ(x_hat - z)。跳过 k=0：z_x[0] 恒等于 X_[0]，更新只会在约束意外推动
  // z_x[0] 时无界累积。
  for (int k = 1; k < horizon_; ++k) {
    admm_data_.lambda_u[k] += sigma * (U_hat[k] - admm_data_.z_u[k]);
    admm_data_.lambda_x[k] += sigma * (X_hat[k] - admm_data_.z_x[k]);
  }
  admm_data_.lambda_x[horizon_] +=
      sigma * (X_hat[horizon_] - admm_data_.z_x[horizon_]);
}

void AdmmIlqrSolver::ScheduleWeights(
    double v, std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  auto weights = config_.trajectory_weights();
  const double speed_scale = std::max(1.0, std::abs(v));
  weights.set_x(weights.x() * speed_scale / 2.0);
  weights.set_y(weights.y() * speed_scale / 2.0);
  weights.set_steer(weights.steer() * std::pow(speed_scale, 2) * 2);
  weights.set_delta_steer(weights.delta_steer() * std::pow(speed_scale, 2) * 2);
  cost_func_.Init(weights);

  // 每步按种子位置取车身下和前视两处曲率的较大值，限制在第 0 步前视值与第 0 步
  // 值之间：只有出急弯时后段权重才降低，且不低于起点前视（绕行回正需要）。
  const auto& ref_line = reference_line_info->reference_line();
  const double end_s = ref_line.reference_points().back().s();
  const double base_s0 = reference_line_info->tractor_sl_boundary().start_s();
  const double look_s0 =
      reference_line_info->tractor_sl_boundary().end_s() + std::abs(v) * 2.0;
  std::vector<TrajectoryWeights> step_weights(horizon_, weights);
  std::vector<double> scales(horizon_, 1.0);
  double tail_min = 1.0;
  double travel = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    if (k > 0) {
      travel += (X_ref_[k].head<2>() - X_ref_[k - 1].head<2>()).norm();
    }
    const double base_kappa =
        ref_line.GetReferencePoint(std::min(base_s0 + travel, end_s)).kappa();
    const double look_kappa =
        ref_line.GetReferencePoint(std::min(look_s0 + travel, end_s)).kappa();
    scales[k] =
        1.0 + 1000.0 * std::max(std::abs(base_kappa), std::abs(look_kappa));
    if (k == 0) {
      tail_min = scales[0] > kSharpCurveScale
                     ? 1.0 + 1000.0 * std::abs(look_kappa)
                     : scales[0];
    } else {
      scales[k] = pnc::Clamp(scales[k], tail_min, scales[0]);
    }

    auto& w = step_weights[k];
    w.set_x(weights.x() * 20.0 * scales[k]);
    w.set_y(weights.y() * 20.0 * scales[k]);
    w.set_steer(weights.steer() / scales[k]);
    w.set_delta_steer(weights.delta_steer() / (20.0 * scales[k]));
    // 航向与 y 同一口径，否则转角幅值代价使轨迹在时域内不回正、回正逐帧后移
    w.set_theta(weights.theta() +
                w.y() * std::pow(speed_scale * kHeadingPreviewTime, 2));
  }
  cost_func_.SetStepWeights(step_weights);
  ADEBUG << "Lane " << reference_line_info->path_id()
         << ", curvature scale step 0/10/30/last: " << scales.front() << "/"
         << scales[std::min(10, horizon_ - 1)] << "/"
         << scales[std::min(30, horizon_ - 1)] << "/" << scales.back();
}

}  // namespace planning
}  // namespace deepway
