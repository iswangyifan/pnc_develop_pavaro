# 决策规划模块 MCTO Task 算法设计文档

| 项目 | 内容 |
| --- | --- |
| 模块 | Planning |
| Task | `MULTI_CANDI_TRAJ_OPTIMIZER` |
| 算法名称 | Multi-Candidate Trajectory Optimizer（MCTO） |
| 文档版本 | v1.0.17 |
| 编制日期 | 2026-09-09 |
| 代码基线 | `test/0909` @ `dd815771` |
| 核心实现 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/` |

## 修订记录

| 版本 | 日期 | 修改内容 |
| --- | --- | --- |
| v1.0.0 | 2026-09-09 | 以当前 MCTO 实现为准，重新整理候选初值、障碍物/道路约束、ADMM-iLQR、轨迹评估、输出验收与降级链路。 |
| v1.0.1 | 2026-10-08 | 无车道线并排车：后方按挂车尾判，原始预测满时域建墙，守原侧、按完整横向余量让并按当前净距托底，种子投影与热启动；虚拟车道不截断障碍物让位；ADMM 收敛改按越墙量；无车道线急停沿上一帧轨迹。 |
| v1.0.2 | 2026-10-08 | 有车道线时的挤压车（和车身纵向重叠、净距不到 1 m）：原始预测满时域，按当前净距托底，种子投影；退到它后面的步也保留横向墙。 |
| v1.0.3 | 2026-10-08 | 无车道线并排车只在并排的步守侧，它车尾过了自车车头就不再建横向墙。 |
| v1.0.4 | 2026-10-08 | 复用上帧轨迹前先按两帧定位差换到当帧车体系。 |
| v1.0.5 | 2026-10-09 | "无车道线"改按有没有车道把两车隔开判：自车车道和领航车线分岔超过 7 m，或自车已驶出自车车道，也算无车道线；无车道线并排车前 2 s 每步取预测和直线外推中横向离种子近的那个。 |
| v1.0.6 | 2026-10-09 | 评估加“离开领航车线”门槛：同车道跟领航车时，上帧选领航车线，换到别的线多付 60。 |
| v1.0.7 | 2026-10-09 | 曲率权重按步调度：出急弯（第 0 步 $s_\kappa>20$）时每步按种子走到的位置取曲率，夹在第 0 步的前视值和第 0 步的值之间，出弯后的步不再沿用车身下的弯道曲率；其余情况不变。 |
| v1.0.8 | 2026-10-10 | iLQR 反推按盒约束处理前轮转角：转角超出这一步的界（幅值、相对名义上一步的速率上限、第 0 步固定）就钉在界上、反馈清零，加速度在此条件下重解，值函数按一般形式更新；加速度仍只在前推截断。 |
| v1.0.9 | 2026-10-11 | 回退 v1.0.1 的无车道线并排车（连同 v1.0.3 的守侧限定）和 v1.0.5（无车道线判据、前 2 s 直线外推）：弯道里从内侧超车的车、减速并到挂车后面的车都被当成并排车，把自车往另一侧推。挤压车用到的种子投影、当前净距托底、按越墙量判收敛，以及虚拟车道不截断障碍物让位保留。无车道线时只是余量拥挤、从后面超上来的车不让。 |
| v1.0.10 | 2026-10-12 | 避让上限：种子出上限超过 0.2 m 的一侧，从那一步起停用、只留路沿，每步边界只算一次、判绕行侧别和路沿半平面共用。跟领航车线的候选在自车起点离该线超过半个车道宽（领航车已在别的车道）时也允许跨车道。 |
| v1.0.11 | 2026-10-14 | 要切进参考线的目标不再 `kNoConflict` 交给纵向，改为 `kYield`：守在当前一侧，自建纵向墙退到它车尾后面。EUDM 的前车可能还是领航车，种子不为它减速。 |
| v1.0.12 | 2026-10-17 | 帧间一致性作用时长 `consistency_time` 2 s → 3 s：种子一帧内横跳时，输出不再跟着在 2 s 处急打方向。 |
| v1.0.13 | 2026-10-27 | 硬边界（路沿/护栏/自然边界/沟）改按 EM 真实边界折线建：车身四角逐点线性化、ADMM 前 10 轮按当前轨迹重建、种子先按硬边界平滑整形、验收按真实几何，间距 0.5 m。不再从"宽度@s"推硬边界（L4-40930）。 |
| v1.0.14 | 2026-10-27 | 无空间让行（`kNoRoom`）从起点按 1.5 m/s² 往障碍物后面退：退不到它车尾后的步也要求比种子少走对应距离，不再只在远端压墙、把刹车拖到 1–2 s 后刹满（L4-40387）。 |
| v1.0.15 | 2026-10-28 | 硬边界三处：Provider 丢掉边界折线里往回走的点（EM 点序折返会把路内外判反，L4-41507）；规划起点已在某侧边界外（掉头从豁口出去、EM 还给原来那条路）本帧不用这一侧（L4-40979）；起点越界按种子走过的路程收回，路程取 max(2 s × 起点车速, 15 m)，起步时不再要求 3 s 内收回（L4-41502）。 |
| v1.0.16 | 2026-10-29 | 硬边界间距随起点车速取：1 m/s 以下 0.3 m、7 m/s 以上 0.5 m、中间线性，路宽层 0.3 m 和出口拒绝口径不变。低速时锥桶和路沿之间的夹道能慢慢过去（L4-41503）。 |
| v1.0.17 | 2026-10-30 | 硬边界线段两端都是硬类型才算硬，路沿接虚拟边界的那段整段按虚拟算。原来按近端点取类型，路沿往路口开口里多伸半段，右转停住后车尾压上去全拒、不起步（L4-41306）。 |

## 1. 文档目的与范围

本文档说明 Planning 模块中 MCTO Task 的当前算法设计与工程实现。MCTO 以 EUDM 闭环前向仿真生成的多条行为候选为初值，对每条候选并行执行带约束 ADMM-iLQR 时空联合优化，然后对求解成功的轨迹统一评估并输出 PathData 与 SpeedData。

本文档以当前 C++ 代码和实际配置为唯一实现基准。早期文档《使用 ADMM 处理约束的并行多模态 iLQR 运动规划算法》用于说明理论背景，但其 MATLAB 函数、椭圆障碍物、结构化车道/纵向采样和历史评估项不代表当前实现。

本文档同时完整描述 `ConstraintProjection` 的障碍物碰撞多边形、道路与车道边界、安全半平面、POCS 投影以及 Solver 出口硬验收算法，不依赖其他约束设计文档。

## 2. 功能定位

### 2.1 Planning 流水线中的位置

MCTO 是 Scenario–Stage–Task 框架中的轨迹级 Optimizer。当前实际在 `PLATOON_FOLLOW_STAGE` 和 `PLATOON_AUTONOMOUS_FOLLOW_STAGE` 中启用，且位于 EUDM 之后：

```text
LaneDecider
  -> 其他传统 Path/Speed Tasks（当前 Platoon 配置中均关闭）
  -> EUDM（生成多行为 future 及交互式障碍物推演）
  -> MCTO（并行约束优化、评估选优、回填 PathData/SpeedData）
  -> Stage::CombinePathAndSpeedProfile
  -> DiscretizedTrajectory
```

`TaskFactory` 先读取 `planning.pb.txt` 中的默认 MCTO 配置，再用 Stage 配置覆盖指定字段。当前两个 Platoon Stage 只将 `enabled` 覆盖为 `true`，其余参数均继承默认值。

### 2.2 核心职责

MCTO 每帧执行以下职责：

1. 从 Planning 起点构造优化初始状态和首段控制连续性基准。
2. 从 `EudmData.opt_future` 构造多条行为导向候选，完成去重、参考线解析和时间重采样。
3. 为每条候选独立构建车辆、障碍物、道路和车道约束。
4. 借助全局线程池并行求解各候选的 ADMM-iLQR 问题。
5. 对求解成功的候选执行有效性、安全、效率、舒适、EUDM 偏好和编队跟随评估。
6. 将最优时空状态/控制序列转换为 Planning 标准路径和速度曲线。
7. 在 EUDM 短时断供或候选全失败时复用上帧轨迹；持续失败或评估无可用候选时生成紧急停车轨迹。

### 2.3 当前代码实现特征

| 方面 | 当前实现 |
| --- | --- |
| 候选来源 | 直接消费 EUDM 的 `opt_future`，每条候选同时带有动作序列、闭环自车轨迹、障碍物反应轨迹和 EUDM 代价。 |
| 初值处理 | 校验候选起点，按动作序列去重，按 MCTO 时间栅格重采样，检查时域覆盖率，并对短尾轨迹做动力学补齐。 |
| 障碍物建模 | 普通感知车辆使用有向矩形，OCC 使用原始凸多边形，并与自车轮廓构造 Minkowski 碰撞多边形。 |
| 障碍物预测 | 优先使用候选级 EUDM 交互推演；无完整推演时回退原始预测，并对短预测执行匀速外推。 |
| 非凸避障 | 依据候选参考轨迹锁定左绕、右绕或纵向跟后分支，再将多边形禁入区转换为安全半平面。 |
| 道路与车道约束 | 使用牵引车四角在地图道路上分别查询边界，并区分地图硬路沿、编队虚拟线和保持车道偏好。 |
| 约束优先级 | 同时维护带舒适余量的 `full` 碰撞多边形和纯物理车身 `geo` 多边形，按“地图路沿 > 车身硬间距 > 舒适余量 > 保持车道”处理冲突。 |
| 求解稳定性 | ADMM 使用过松弛、可选罚参数增长和穿透停滞检测；输出前再做控制限幅和动力学重积分。 |
| 候选验收与选优 | 先执行物理车身碰撞和地图道路硬验收，再根据安全、效率、舒适性、EUDM 偏好和编队跟随代价选择最优轨迹。 |
| 断供降级 | EUDM 短时断供时将上帧轨迹平移后复用，最多连续复用 5 帧，超限后生成紧急停车轨迹。 |

## 3. 总体架构与数据流

### 3.1 组件划分

| 组件 | 职责 | 主要类/函数 |
| --- | --- | --- |
| Task 编排器 | 准备起点、建候选、并行求解、评估输出、降级 | `MultiCandiTrajOptimizer` |
| EUDM 适配器 | 状态插值、控制零阶保持、前车标记采样、候选推演查找 | `eudm_adapter.*` |
| 动力学 | 运动学自行车模型积分与线性化 | `BicycleModel` |
| 目标函数 | 跟踪、控制、控制变化率和 ADMM 增广项 | `CostFunction` |
| ADMM-iLQR 求解器 | iLQR 原始变量更新、约束投影、对偶更新、收敛和出口验收 | `AdmmIlqrSolver` |
| 障碍物筛选器 | 语义过滤、几何预筛、EUDM/原始预测对齐 | `ObstacleSelector` |
| 约束投影器 | 控制 Box 投影、碰撞多边形、障碍物/道路半平面、POCS、出口硬验收 | `ConstraintProjection` |
| 轨迹评估器 | 候选有效性检查和多项代价累加 | `TrajectoryEvaluator` |
| 降级横向控制 | 紧急停车时沿参考线跟踪 | `PurePursuitController` |

`controller/idm.*` 被 EUDM 前向仿真复用，但 MCTO 本身当前不直接调用 `IntelligentDriverModel`；MCTO 配置中的 `idm_configs` 因此不影响当前 Task 求解与降级。

### 3.2 单帧执行流程

```mermaid
flowchart TD
    A[Process] --> B{enabled 且指针有效}
    B -- 否 --> B1[关闭时返回 true<br/>入参无效返回 false]
    B -- 是 --> C[Prepare<br/>构造 x0、u-1 基准]
    C --> D[BuildCandidates<br/>读 EUDM、去重、重采样]
    D --> E{candidate 非空}
    E -- 否 --> F[FallbackToLastTrajectory]
    E -- 是 --> G[线程池并行求解<br/>每候选独立 Solver]
    G --> H{至少一条成功}
    H -- 否 --> F
    H -- 是 --> I[Evaluate<br/>有效性检查+代价选优]
    I --> J{选出有效候选}
    J -- 否 --> K[生成 8 s 紧急停车轨迹]
    J -- 是 --> L[转换 PathData / SpeedData<br/>缓存最优轨迹]
    F --> M{上帧缓存可用<br/>且连续复用 <= 5}
    M -- 是 --> N[平移 1 点+尾部动力学外推]
    M -- 否 --> K
```

### 3.3 关键数据结构

#### 优化状态和控制

```text
State   = [x, y, theta, v]^T     维度 4
Control = [a, delta]^T           维度 2
```

`delta` 在当前代码中是前轮转角，不是转角速率。状态参考点是牵引车后轴点。

#### `CandidateTrajectory`

| 字段 | 含义 |
| --- | --- |
| `controls` | EUDM 控制重采样结果，作为 iLQR 热启动 |
| `reference` | EUDM 自车轨迹重采样结果，作为跟踪参考和约束线性化基准 |
| `ref_line_info` | 候选目标参考线，用于道路/车道约束 |
| `eudm_scenario` | 该 future 的第 0 个 realized scenario，提供候选级障碍物交互推演 |
| `eudm_allow_cross_lane` | EUDM 是否允许候选整车跨出车道 |
| `eudm_cost` | EUDM 上层决策代价，进入最终评估 |

#### `ConstraintObstacle`

约束层将障碍物统一表示为：凸的车体局部轮廓、$N+1$ 个预测状态、逐步 `is_lead` 标志、带安全余量的 `collision_polys` 和纯车身的 `geo_polys`。

## 4. 接口说明

### 4.1 Task 调用接口

```cpp
bool Process(std::shared_ptr<ReferenceLineInfo> reference_line_info,
             Frame* frame);
```

#### 输入

| 输入 | 使用内容 |
| --- | --- |
| `ReferenceLineInfo` | 当前 Stage 选中的基准参考线、巡航速度、车体 SL 边界、`PathDecision`、路/车道宽度、PathData 和 SpeedData 输出容器 |
| `Frame::planning_start_point()` | 优化固定起点 $x_0$，以及前一段加速度/曲率转换得到的 $u_{-1}$ |
| `Frame::eudm_data()` | `opt_future`、`backup_future`、动作序列、自车闭环轨迹和关键障碍物推演 |
| `Frame::obstacles()` | 评估器障碍物集合 |
| `Frame` 参考线集 | 按 `target_lane_id` 定位候选参考线，定位真实车道中心线和编队领航车轨迹 |
| `PlanningInternal` | 约束层和上下文依赖；MCTO 本体不写独立 PlanningStatus |
| `TruckConfigProvider` | 牵引车/挂车尺寸、轴距、转向比和转向限制 |
| `TruckStateProvider` | 当前可用最大加速度和挂车连接状态 |
| `LeadVehicle` | 编队队长有效性、速度、变道状态和障碍物 ID |

#### 输出

MCTO 将选中轨迹回填到调用时传入的 `reference_line_info`：

- `PathData.planned_path`：$N+1$ 个 PathPoint，包括 $x,y,\theta,s,\kappa$ 及后处理得到的 $d\kappa$。
- `SpeedData`：$N+1$ 个 SpeedPoint，包括 $t,s,v,a,da$。
- Stage 在所有 Task 完成后调用 `CombinePathAndSpeedProfile()` 合成 `DiscretizedTrajectory`。

注意：即使最优候选来自另一条 `candidate.ref_line_info`，当前代码仍将结果写入 `Process()` 入参的 `reference_line_info`。候选参考线主要用于约束构建、轨迹横向投影和标签评估。

### 4.2 返回值与失败语义

| 情况 | 行为 | `Process()` 返回 |
| --- | --- | --- |
| `enabled=false` | 跳过 Task | `true` |
| `reference_line_info` 或 `frame` 为空 | 不处理 | `false` |
| EUDM 无候选/候选全求解失败 | 复用上帧轨迹，不可复用时紧急停车 | 降级轨迹生成成功则 `true` |
| 评估器无有效候选 | 立即生成紧急停车 | 成功则 `true` |
| 选中候选但 Path/Speed 转换失败 | 不再尝试上帧复用 | `false` |
| Task 返回 `false` | Stage 记录 `kMultiCandiTrajOptimizerFailed`，将参考线设为不可驶 | `false` |

## 5. 优化问题建模

### 5.1 离散运动学模型

时间步长为 $\Delta t$，轴距为 $L$。当前采用后轴点运动学自行车模型，并用 Forward Euler 离散化：

$$
x_{k+1}=x_k+v_k\cos\theta_k\Delta t,
$$

$$
y_{k+1}=y_k+v_k\sin\theta_k\Delta t,
$$

$$
\theta_{k+1}=\theta_k+\frac{v_k}{L}\tan\delta_k\Delta t,
$$

$$
v_{k+1}=\max(0,v_k+a_k\Delta t).
$$

iLQR 反向传播使用该模型对状态和控制的一阶 Jacobian $A_k$ 和 $B_k$。当 $v_k+a_k\Delta t\le0$ 触发速度下限时，速度输出对 $v_k$ 和 $a_k$ 的梯度都置零，避免反向传播继续推荐刹车。

### 5.2 目标函数

令候选的 EUDM 重采样状态为 $x_k^{ref}$，ADMM 一致性变量为 $z_k^x,z_k^u$，未缩放对偶变量为 $\lambda_k^x,\lambda_k^u$，罚参数为 $\sigma$。当前代码中的阶段代价为：

$$
\begin{aligned}
\ell_k={}&\frac12(x_k-x_k^{ref})^TQ(x_k-x_k^{ref})
+\frac12u_k^TRu_k\\
&+\frac12(u_k-u_{k-1})^TR_d(u_k-u_{k-1})\\
&+\frac{\sigma}{2}\left\|x_k-\left(z_k^x-\frac{\lambda_k^x}{\sigma}\right)\right\|^2\\
&+\frac{\sigma}{2}\left\|u_k-\left(z_k^u-\frac{\lambda_k^u}{\sigma}\right)\right\|^2.
\end{aligned}
$$

终端代价为：

$$
\ell_N=\frac12(x_N-x_N^{ref})^TQ_f(x_N-x_N^{ref})
+\frac{\sigma}{2}\left\|x_N-\left(z_N^x-\frac{\lambda_N^x}{\sigma}\right)\right\|^2.
$$

$Q,Q_f,R,R_d$ 均为配置权重组成的对角阵，其中 $Q,R,R_d$ 按步调度，见 5.3。$u_{-1}$ 由 Planning 起点的加速度和曲率转成的前轮转角构成，所以 $u_0$ 的变化率代价不会被错误地拉向零控制。

实现上，每步对当前 $u_k$ 求导时将 $u_{k-1}$ 视为常量，`lux` 置零；没有将下一步 $(u_{k+1}-u_k)$ 对 $u_k$ 的交叉影响组成跨时刻块 Hessian。因此这是对上述控制变化率代价的逐步 iLQR 近似实现。

帧间一致性：非重规划、且起点离上一帧发布轨迹不超过 0.5 m 时，前 $T_c$=`consistency_time` 秒内每步再加一项，把位置往上一帧轨迹的法向拉、转角往上一帧对应点的转角拉，权重为 `consistency`$\cdot(1-k\Delta t/T_c)$ 乘该步的 $y$ 权重（转角项乘转角权重），到 $T_c$ 降到 0。$T_c$ 取 3 s：取 2 s 时，EUDM 种子一帧内横跳（如等空档结束直接贴领航车线），跳得最大的 2 s 处已基本不受约束，输出跟着跳（L4-38794）。

### 5.3 速度和曲率自适应权重

求解前按起点车速 $v$ 调度跟踪与转向权重，曲率相关的部分按步取。定义：

$$
s_v=\max(1,|v|),\qquad
\hat s_{\kappa,k}=1+1000\max\left(|\kappa(s^{base}_0+d_k)|,\ |\kappa(s^{look}_0+d_k)|\right),
$$

$$
s_{\kappa,0}=\hat s_{\kappa,0},\qquad
s_{\kappa,k}=\mathrm{clamp}\left(\hat s_{\kappa,k},\ s_{min},\ s_{\kappa,0}\right),\ k\ge1,
\qquad
s_{min}=\begin{cases}1+1000|\kappa(s^{look}_0)|,& s_{\kappa,0}>20\\ s_{\kappa,0},&\text{否则}\end{cases}
$$

其中 $s^{base}_0$ 是牵引车在参考线上的后沿，$s^{look}_0$ 是牵引车前沿加前视距离 $2|v|$，$d_k$ 是种子走到第 $k$ 步的弧长，超出参考线末端时取末端。后段不超过第 0 步，也不低于第 0 步的前视值，且第 0 步要比约 R50 m 的弯还急（$s_{\kappa,0}>20$），所以只有出急弯时后段才降；入弯、稳态弯道、缓弯和变道都和整条轨迹用第 0 步的值一样。第 $k$ 步的阶段权重为：

$$
w_{x,k}' = w_x\frac{s_v}{2}\cdot20s_{\kappa,k},
\quad
w_{y,k}' = w_y\frac{s_v}{2}\cdot20s_{\kappa,k},
\quad
w_{\theta,k}' = w_\theta + w_{y,k}'(s_vT_h)^2,
$$

$$
w_{\delta,k}'=w_\delta\cdot2s_v^2/s_{\kappa,k},
\quad
w_{\Delta\delta,k}'=w_{\Delta\delta}\cdot2s_v^2/(20s_{\kappa,k}),
$$

$T_h=1.5$ s。终端权重和其余权重不变。该调度在高速时增大位置和转向稳定性约束；种子在弯里的步增强位置跟踪，同时降低转向和转向变化权重，给急弯留出必要的转向自由度。

曲率按步取是为了出弯。只按起点取时，车身还压在掉头弧上（$\kappa\approx0.1$，$s_\kappa\approx100$），已经是直道的后半段也按弯道调，横向位置权重约放大 100 倍、转角变化权重约缩小 2000 倍。起点转角比种子大、回正又受横向 jerk 限速时，优化器猛拉回种子甩过头，轨迹先左后右画龙（L4-36274）。后段只降到前视值、不降到 1：直道权重下转角幅值代价很大，变道收尾和绕行后回正那点反打都不肯打，末端会出路沿被拒（L4-35180）；后段压在 20 也不够，掉头出口照样甩。缓弯和变道里车身下和前视的曲率差多是参考线噪声，不降。

### 5.4 约束集

MCTO 的约束包括：

- 固定初始状态：$x_0=x_{planning\_start}$。
- 非线性运动学等式约束：$x_{k+1}=f(x_k,u_k)$。
- 加速度边界：$[FLAGS\_longitudinal\_acceleration\_lower\_bound-0.5,\ TruckStateProvider::GetMaxAcceleration()+0.5]$。
- 前轮转角边界：$\pm950^\circ/steer\_ratio$。
- 前轮转角速率：相邻步转角差不超过 $J_{lat}L\Delta t/v_k^2$（$J_{lat}=1\ \mathrm{m/s^3}$，即横向 jerk），第 0 步转角固定为规划起点曲率。前推时截断，反推按盒约束处理（§8.2）。
- 速度边界：$0\le v\le30\ \mathrm{m/s}$。
- 相对参考航向误差：$|\Delta\theta|\le\pi/10$。
- 相邻步航向变化：不超过运动学转向极限与参考航向变化 $1.2$ 倍的较大值。
- 障碍物碰撞约束：候选锁定的安全半平面。
- 地图物理道路边界：牵引车四角共同收紧后的左右半平面。
- EUDM 不允许跨车道时的车道保持范围。

## 6. 候选轨迹与初值处理

### 6.1 候选来源与优先级

MCTO 只遍历 `EudmData.opt_future`，不直接使用 `simulated_futures`。上游 EUDM 已经完成动作树分支、关键场景生成、多交通参与者闭环前向仿真和行为评估。其自车初始轨迹通常由 IDM/CACC 类纵向控制、Pure Pursuit 横向跟踪和运动学前推生成，同时携带交互障碍物的反应轨迹。因此 MCTO 接收的不是纯几何采样线，而是已经体现行为语义、纵横向闭环反应和交互预测的动力学近似可执行种子。

对每条 future：

1. `future.cost` 必须是有限数。
2. `realized_scenarios` 必须非空，当前只使用第 0 个 scenario。
3. scenario 中的 `ego_trajectory` 至少有 2 个点。
4. 自车轨迹首点与 Planning 起点的平面距离不得超过 2 m，超过说明可能不是本帧 EUDM 输出。
5. EUDM 轨迹对 MCTO 时域的覆盖率不得低于 80%。

只要至少一条 `opt_future` 成功建立候选，就不使用 `backup_future`。仅当没有任何可用主候选时，才尝试将 EUDM 的备份减速轨迹作为唯一候选。

### 6.2 动作序列去重

MCTO 对 `ActionSequence.dcp_actions` 生成签名：

```text
lat_action:lon_action|lat_action:lon_action|...
```

`during_time<=kMathEpsilon` 的动作层不进入签名，因为它不产生仿真步。签名重复的 future 会解出同一条轨迹，只保留第一条，避免重复 iLQR 开销。当前签名不包含 `target_lane_id`、主动作字段和正时长的具体数值；实现假设相同非零动作序列代表等价轨迹。

### 6.3 候选参考线解析

1. 首选 `action_sequence.target_lane_id` 对应的 `ReferenceLineInfo`。
2. `target_lane_id` 为空时使用 `frame->ego_lane_id()`，这主要覆盖 `PLATOON_FOLLOWING` 找不到队长参考线的情况。
3. 按 ID 仍找不到时，回退到 `Process()` 入参参考线。
4. 最终仍为空则放弃该候选。

### 6.4 EUDM 跨车道决策映射

以下任一条件成立时，`eudm_allow_cross_lane=true`：

- 主横向动作是 `LANE_CHANGE_LEFT`、`LANE_CHANGE_RIGHT` 或 `NUDGE`。
- 候选走在 `LEADING_VEHICLE_CRUISE_PATH` 或 `LEADING_VEHICLE_LANE_CHANGE_PATH` 上，且有效领航车正在变道。
- 候选走在上述领航车路径上，且自车起点离该线超过它的半个车道宽：领航车已在别的车道，跟它走本身就是换道（领航车变完道、自车被侧车挡住后才跟）。

`LANE_KEEPING` 和普通 `PLATOON_FOLLOWING` 默认不允许整车跨车道，但约束层允许车身正常压线或为避障对低优先级车道偏好退让。

### 6.5 时间重采样

设 EUDM 时间原点为 $t_0$，MCTO 在 $t_0+k\Delta t$ 上构造 $N+1$ 个参考状态：

- $x,y,v$ 在相邻 EUDM 点之间线性插值。
- $\theta$ 在归一化后的最短角差上插值，避免 $\pm\pi$ 处跳变。
- EUDM 点 $k$ 保存的控制对应 $k-1\rightarrow k$ 区间，因此 MCTO 在每个控制区间中点 $t_0+(k-0.5)\Delta t$ 做零阶保持采样。
- 如果 EUDM 覆盖超过 80% 但尾部仍不足，剩余控制补零，状态用自行车模型向前积分补到 $N+1$。

求解器中再强制 $x_0^{ref}=x_0$，道路恢复余量一定从真实 Planning 起点计算，不会因 EUDM 种子的小偏差而放宽硬路沿。

### 6.6 热启动与上帧缓存的区别

- `enable_warm_start=true` 指“使用本帧 EUDM 重采样的控制序列作为 iLQR 初值”，不是跨帧 solver 热启动。
- `last_states_`/`last_controls_` 只用于 EUDM 断供降级，不作为正常 ADMM-iLQR 的初值。
- 每条候选每帧都创建新的 `AdmmIlqrSolver`，$z$ 和 $\lambda$ 不跨帧、不跨候选复用。

## 7. 障碍物与道路约束

### 7.1 候选级障碍物预测

每条候选将自己的 `EudmScenario` 传给 `ConstraintProjection`。若 scenario 中能找到同 ID 障碍物，且其推演轨迹至少 2 点并覆盖完整优化时域，约束层使用 EUDM 推演。否则使用障碍物原始预测。

有车道线时，和自车车身纵向重叠、车身净距已不到 1 m 并排净距的车记为挤压车，换原始预测、取满时域。它贴在旁边，不能指望它按 EUDM 推演让开。

对原始预测短于优化时域的动态障碍物，末点之后按末点速度和航向匀速外推；静态障碍物等价于保持不动。这避免了 `GetPointAtTime()` 超出预测时域时固定在末点，从而在候选尾部虚构一堵墙。

### 7.2 障碍物语义筛选

`ObstacleSelector` 先做语义过滤，再做保守几何预筛。主要规则如下：

- 跳过空指针和虚拟障碍物。
- OCC 仅在非领航车、$|v|<0.5$ m/s 且自车速度不高于 30 km/h 时进入约束；同一原始 OCC 的多个分解 OBB 只保留一份原始凸多边形。
- 后方障碍物只有在本候选中可获得 EUDM 推演时才保留；无论如何跳过距离自车后方 20 m 以外的障碍物。
- 跳过横向范围与牵引车车身重叠的后方障碍物：车距由它自己维持，它也无法从正后方横向挤压自车，预测出的几何重叠只能来自感知或预测误差，规划侧既躲不掉也不应躲。隔壁车道的后车仍然保留，自车横移时不能挤上去。
- 编队领航车由 CACC 维持纵向间距，不进入碰撞投影。
- 已有 `stop` 或 `ignore` 纵向决策的障碍物跳过。
- 位于自车前方、横向覆盖 $[-1.5,1.5]$ m 且已有 `follow` 决策的障碍物跳过，避免横向投影与纵向跟车冲突。
- 超过领航车且横向与队长重叠的障碍物跳过。
- 对向车/自行车在既有 gflag 远距离阈值外时跳过。

通过语义规则的障碍物，只有在整个时域中可能进入从碰撞外接圆和 3 m 冲突窗口反推出的保守范围时才保留。

### 7.3 自车与障碍物轮廓

普通感知车辆按有向矩形建模，且长宽不小于 $4.5\times1.8$ m。OCC 使用原始凸多边形，不使用分解后只覆盖局部的 OBB。

自车轮廓以牵引车后轴点为参考。前向余量是跟车距离，低速时从配置值逐渐退到 1 m 停车间距，30 km/h 时达到配置值。横向余量在 30 km/h 以下使用配置值，30–60 km/h 线性增加 0.4 m，60 km/h 以上保持。

挂车后部伸出按速度渐进纳入轮廓：25 km/h 以下仅使用牵引车后伸，55 km/h 以上使用完整挂车长度，中间线性插值。这是因为低速急弯时挂车实际向弯内切，若仍用与牵引车同航向的长盒子，会错误扫向弯外。

设牵引车长、宽分别为 $L_e,W_e$，后轴到车体中心的纵向偏置为 $d_c$，速度相关后伸量为 $r(v)$。第 $k$ 步在自车坐标系中的前、后、左右边界为：

$$
\begin{aligned}
x_{front}^{full}&=d_c+\frac{L_e}{2}+m_{lon},\\
x_{rear}^{full}&=-r(v_k)-0.5,\\
y_{left/right}^{full}&=\pm\left(\frac{W_e}{2}+m_{lat}\right),\\
x_{front}^{geo}&=d_c+\frac{L_e}{2},\qquad
x_{rear}^{geo}=-r(v_k),\\
y_{left/right}^{geo}&=\pm\frac{W_e}{2}.
\end{aligned}
$$

实现将这些角点按参考航向 $\theta_k^{ref}$ 旋转到世界系并取反，得到以后轴状态点为平移变量的 $-E_k^{full}$ 和 $-E_k^{geo}$。OCC 不使用普通障碍物的速度相关余量，而固定使用纵向 1.0 m、横向 0.2 m 余量。

### 7.4 Minkowski 碰撞多边形

设第 $k$ 步障碍物轮廓为 $O_k$，自车相对后轴参考点的轮廓为 $E_k$，则禁入区为：

![Minkowski 碰撞多边形：将车身与障碍物相交转换为后轴点是否进入禁入区](images/constraint_projection_minkowski.png)

*图 7-1　Minkowski 和将“车碰车”等价转换为“点进区域”。*

$$
\mathcal C_k=O_k\oplus(-E_k).
$$

后轴点 $p_k$ 落入 $\mathcal C_k$ 当且仅当自车轮廓与障碍物相交。实现同时构建：

- `full`：物理车身叠加速度相关的安全余量，用于理想安全墙和诊断。
- `geo`：纯物理车身，用于真实碰撞判定、绕行法向和约束放松下界。

对规范化凸多边形，Minkowski 和用边极角归并在 $O(|O|+|E|)$ 时间内完成。还通过逐步外接圆剪枝和静态位姿/航向复用减少构造开销。

构造流程如下：

1. 将障碍物本地轮廓按预测位姿 $(x_k^o,y_k^o,\theta_k^o)$ 变换到世界坐标系，得到 $O_k$。
2. 将 $O_k$ 和对应的 $-E_k^{full}$、$-E_k^{geo}$ 分别作 Minkowski 和，得到 $\mathcal C_k^{full}$ 与 $\mathcal C_k^{geo}$。
3. 统一顶点为逆时针方向，去除重复/共线点，并从最低顶点开始存储。
4. 对每条边 $a_j\rightarrow a_{j+1}$ 预计算外法向 $g_j$ 与偏置 $c_j=g_j^Ta_j$，因而多边形内部可表示为 $g_j^Tp\le c_j$。
5. 同时缓存 AABB，用于点包含与穿透检查的快速排除。

候选级粗筛半径为：

$$
R_{select}=R_e+R_o+\sqrt{2}R_{conflict},
$$

其中 $R_e$ 是含安全余量的自车最大外接半径，$R_o$ 是障碍物轮廓半径，$R_{conflict}=3$ m。逐步构造再额外加入 5 m 的种子轨迹漂移余量。若障碍物位姿、障碍物航向、自车参考航向和后伸量分别在 $10^{-9}$ m²、$5\times10^{-4}$ rad、$5\times10^{-4}$ rad 和 0.02 m 容差内不变，直接复用上一个已构造步的多边形。

多边形的有符号距离定义为：

$$
d(\mathcal C,p)=\max_j(g_j^Tp-c_j).
$$

$d<0$ 表示后轴点在禁入区内，$-d$ 是相对最近边的穿透深度；$d\ge0$ 表示在外部。外部最近特征为顶点时，该值是真实欧式距离的下界，因此剪枝半径使用 $\sqrt2$ 保守因子。

### 7.5 从非凸禁入区到安全半平面

凸多边形 $\mathcal C$ 的外部是非凸集。MCTO 使用参考轨迹先锁定一个安全分支，使约束化为：

![障碍物左绕分支与安全半平面](images/constraint_projection_obstacle_halfplane.png)

*图 7-2　锁定左绕分支后，禁入区外部被转换为单个凸安全半平面。*

$$
n^Tp\ge \max_{c\in\mathcal C}n^Tc=b.
$$

绕行决策顺序为：

1. 从第 1 步起查找参考轨迹相对 `geo` 的最严重穿透；超过 0.05 m 即是真实车身冲突。
2. 若无车身冲突，再检查 `full` 安全余量是否持续不足。短暂余量擦边不触发横向躲避。
3. 根据障碍物中心相对参考切向的交叉积，障碍物在左则优先右绕，在右则优先左绕。
4. 使用同一套道路/车道横向边界检查优先侧是否真能通过；不能则换侧。
5. 两侧都无法通过时改为纵向墙，要求候选保持在障碍物后方。

半平面在每条候选开始 ADMM 前仅构建一次，不在 ADMM 迭代中重新选左/右分支或线性化位置，避免非凸分支来回切换导致极限环。

#### 7.5.1 冲突窗口判定

算法从 $k=1$ 开始，因为 $X_0$ 是不可修改的固定初始状态。先在 $\mathcal C_k^{geo}$ 上查找 $-d>0.05$ m 的步，只要存在一步即视为物理车身冲突，并使用穿透最深的步 $k^*$ 决定绕行方向。

若物理车身没有冲突，再检查 $\mathcal C_k^{full}$ 的安全余量拥挤。为避免对短暂擦边做不可达横移，要求冲突步数至少为：

$$
N_{min}=\left\lceil\frac{2\sqrt{m_{lat}/a_{lat}}}{\Delta t}\right\rceil,
\qquad a_{lat}=2\ \text{m/s}^2.
$$

对 EUDM 标记为本步前车且确实位于自车参考点前方的障碍物，跳过这一步的 `full` 横向拥挤检查，由纵向跟车处理间距。若无物理冲突且持续拥挤不成立，该障碍物返回 `kNoConflict`，不生成任何墙。

只是余量拥挤、且冲突开始那步它不在自车前方时，它比自车快（从后面超上来）或两车长时间并行，只留 1 m 并排净距；自车在超它时按完整余量让。无车道线时它从后面超上来就不让，返回 `kNoConflict`：横向是它的事；没有车道线截住避让量，按并排净距让会一路把自车推向另一侧，弯道里两辆长车按刚体算，净距还会少算几十厘米。

只是余量拥挤时还要看它是不是要切进本候选的参考线：原始预测里它的边缘压到参考线半个自车宽以内，且自车按 2 m/s² 刹得住、退得到它车尾后面（`IsCutInAhead`）。是则不横向躲，按 7.5.2 的交叉积定侧别后返回 `kYieldLeft/kYieldRight`，换原始预测，在它车尾前建纵向墙，没退到它后面的步守在这一侧。以前这种目标直接 `kNoConflict`、交给纵向减速，但 EUDM 的自车前车可能还是领航车，种子不减速，自车会追上去和它并排（L4-38099）。

已知问题：种子不减速时，纵向墙和种子跟踪方向相反，ADMM 容易在墙的最后一步（`last_step`，5 s）跑满迭代，墙后加速追种子终点。只放开终端权重无效，阶段位置权重按车速和曲率放大后合计是终端的数倍。根治要靠 EUDM 把切入车选为前车。

#### 7.5.2 左右分支与可行性检查

在最严重冲突步，令自车切向 $t_k=(\cos\theta_k^{ref},\sin\theta_k^{ref})$，从自车参考点到障碍物中心的向量为 $r_k$。计算二维交叉积：

$$
c=t_{k,x}r_{k,y}-t_{k,y}r_{k,x}.
$$

$c>0$ 表示障碍物在自车左侧，优先右绕；否则优先左绕。如果只是 `full` 余量拥挤，直接保持该参考侧别做轻微让行，不用可通过性否决候选。

对物理车身冲突，先将冲突时刻的障碍物轮廓投影到候选参考线，得到 $[l_o^{min},l_o^{max}]$；再用第 7.7 节同源的横向边界 $[l_{motion}^{min},l_{motion}^{max}]$ 验证通道。设牵引车半宽加硬间距为：

$$
w_{pass}=\frac{W_e}{2}+0.2.
$$

则左、右侧通过条件分别为：

$$
l_o^{max}+w_{pass}\le l_{motion}^{max},\qquad
l_o^{min}-w_{pass}\ge l_{motion}^{min}.
$$

优先侧不可行时切换至另一侧；两侧都不可行时返回 `kBlocked`，后续生成纵向跟后墙。障碍物轮廓无法投影到 SL，或道路横向边界无法构造时，也按 `kBlocked` 保守处理。

挤压车照常走上述分支，让不开时仍减速退到它后面。但退得到它后面的步，横向墙也保留，不只留纵向墙：真退到它后面之前它还贴在旁边，轨迹不能先往它那边回。

让行的纵向墙逐步看退不退得到它车尾后面：按减速度 $a_r$ 从 0 s 刹，第 $k$ 步最多比种子少走 $\Delta_k$。退得到的步墙在车尾前；退不到的步，切入、贴近要并进来的挤压车、快车先过这几种让行墙在种子处，即不限纵向，$a_r=2$ m/s²。无空间让行（`kNoRoom`）改为 $a_r=1.5$ m/s²，退不到的步也要求比种子至少少走 $\Delta_k$，从起点就往它后面退。否则种子不减速时墙只在 3.5–4 s 后压到车尾，跟踪代价把刹车拖到 1–2 s 后再刹到 −4.5，每帧重复，车实际不减速（L4-40387）。

#### 7.5.3 障碍物半平面构造

对每个有效预测步，仅当 $d(\mathcal C_k^{full},p_k^{ref})\le3$ m 时建墙。定义自车法向 $n_k^{ego}=(-\sin\theta_k^{ref},\cos\theta_k^{ref})$：

- 左绕的初始法向为 $n_k^{ego}$，右绕为 $-n_k^{ego}$。
- 如果参考点位于 $\mathcal C_k^{geo}$ 外，则计算多边形上最近点 $q_k$，候选几何法向为 $(p_k^{ref}-q_k)/\|p_k^{ref}-q_k\|$。只有它与决策侧法向的点积不小于 $-0.2$，且在切向上的绝对分量不大于 0.2 时，才用该几何法向；否则保留纯横向法向。例外：最近点在目标车身侧面（几何法向与目标航向点积绝对值不大于 0.2，occ 除外）时，切向分量放宽到 $\sqrt{1-0.9^2}\approx0.44$，超出则转到该上限。否则两车有夹角时纯横向法向会把目标远端车角算进来，转弯时多推几米。
- `kBlocked` 使用 $n=-t_k$，仅当碰撞多边形的最后方支撑位置仍在参考点前方时生成墙，避免得到“要求自车倒退”的不可行约束。

对单位安全法向 $n$，完整安全墙的偏置为 $b_{full}=h_{\mathcal C^{full}}(n)$，其中支撑函数为：

$$
h_{\mathcal C}(n)=\max_{c\in\mathcal C}n^Tc.
$$

与每条完整墙同时记录可放松下界：

$$
\begin{aligned}
b_{floor}&=h_{\mathcal C^{geo}}(n)+m_{hard},\\
m_{hard}&=|n^Tn_k^{ego}|\cdot0.2+|n^Tt_k|\cdot0.5.
\end{aligned}
$$

其中 0.2 m 是横向硬间距，0.5 m 是纵向后部硬间距。实际保存的下界不超过完整墙，避免极端方向上 `geo+硬间距` 反而比 `full` 更严。

### 7.6 可达性限制与约束优先级

对法向 $n$ 上的完整安全墙，限制近端可达位置：

$$
b_k=\min\left(b_{full},n^Tp_k^{ref}+r_k\right),
$$

$$
r_k=|n^Tn_k^{ego}|\min\left(\frac12a_{lat}t_k^2,\ \frac14\kappa_{max}s_k^2\right)+|n^Tt_k|\frac12a_{lon}t_k^2,
\qquad a_{lat}=a_{lon}=2\ \text{m/s}^2,
$$

其中 $t_k=k\Delta t$，$s_k$ 为种子走到第 $k$ 步的弧长，$\kappa_{max}$ 为打满方向的曲率。卡车横移只能靠往前开，$\frac14\kappa_{max}s_k^2$ 是走完 $s_k$ 先打满再回正能挪出的最大横移。纵向归 EUDM，墙不要求种子的运动做不到的横移，否则会逼优化器加速去换。如果障碍物墙与道路墙无交集，则用 4 个等级将障碍物墙从 `full` 逐步放松到 `geo+硬间距`，每级检查一次，刚恢复可行就停止。

挤压车的墙另按当前车身净距托底：$b_k\leftarrow\max(b_k,\min(b_{par},h_{\mathcal C^{geo}}(n)+c_0))$，$c_0$ 为起始时刻的车身净距、封顶到 1 m 并排净距，即不许比现在更靠近它。

可达性裁剪同时作用于 $b_{full}$ 和 $b_{floor}$。对于第 $k$ 步的半平面，最终偏置是几何安全位置与从参考点出发的可达位置中的较小者。这可避免在较短时间内把 $z$ 投影到动力学无法到达的远处。

每一步先使用 6 轮 POCS 检查完整半平面集。若残余违反量大于 $10^{-3}$ m，对所有墙的偏置执行：

$$
b_j(\alpha)=(1-\alpha)b_j^{full}+\alpha b_j^{floor},
\qquad \alpha\in\{0.25,0.5,0.75,1.0\}.
$$

道路墙的 $b_j^{floor}=b_j^{full}$，因此不会被放松；障碍物墙最多放松到物理车身加硬间距。某一级恢复可行后立即停止，不会把其他可行时刻的安全余量一并放空。

约束硬度顺序为：

```text
地图物理路沿 > 物理车身 + 硬间距 > 障碍物舒适余量 > 保持车道偏好
```

### 7.7 道路与车道边界

约束层优先查找附近真实 `LANE_CENTER_LINE`，用牵引车四个角点在各自 $s$ 位置查询道路左右宽度，对后轴点沿候选参考线法向的可移动区间取交集。每个角点保留 0.2 m 硬路沿间距。

找不到真实车道时回退编队虚拟参考线。虚拟线路宽不视为物理路沿，只对参考点建塑形墙并记录诊断，不直接据此拒绝候选。

若 EUDM 不允许跨车道，则在道路范围内叠加车道线限制。自车起点已压车道线时，临时容许量在 3 s 内线性收回。起点已有物理道路越界时，只使用起点越界量按种子走过的路程以 smoothstep 收回（7.7.3），不允许未来种子轨迹扩大硬路沿。

![牵引车四角点共同收紧道路横向可行区间](images/constraint_projection_road_bounds.png)

*图 7-3　每个车身角点都产生一个可移动区间，其交集为后轴参考点的道路可行区间。*

#### 7.7.1 边界基准线选择

对候选点在本候选参考线上的投影脚点 $o_k$，遍历 `Frame` 中的 `LANE_CENTER_LINE`。候选地图车道需同时满足：

- 投影横向位置不超过车道左右宽度外 0.5 m；
- 前方剩余长度不少于 30 m。

当前参考线如果满足条件则优先返回，否则选绝对横向偏差最小的地图车道。找到时使用其 `GetRoadWidth()` 作为物理道路边界；找不到时使用本候选参考线，但标记 `road_from_map=false`。

#### 7.7.2 四角点道路可行区间

令候选参考线在 $o_k$ 处的左法向为 $n_{ref}$，待求的后轴横向平移为 $\delta$，即 $p_k'=p_k^{ref}+\delta n_{ref}$。对牵引车每个角点 $c$ 执行 `XYToSL()` 得到 $(s_c,l_c)$，读取该处道路左、右宽度 $w_l(s_c),w_r(s_c)$，并计算道路法向与候选法向的缩放系数：

$$
s_c^{scale}=n_{road}(s_c)^Tn_{ref}.
$$

若 $|s_c^{scale}|<0.9$，说明两条参考线局部近似正交，视为错配车道并放弃该步边界。否则该角点允许的平移区间为：

$$
\delta_c^{min}=\frac{-w_r(s_c)+0.2-l_c}{s_c^{scale}},\qquad
\delta_c^{max}=\frac{w_l(s_c)-0.2-l_c}{s_c^{scale}}.
$$

若缩放系数为负则交换两个端点。四角点区间的交集为：

$$
\delta^{min}=\max_c\delta_c^{min},\qquad
\delta^{max}=\min_c\delta_c^{max}.
$$

设后轴参考点当前相对 $o_k$ 的横向位置为 $l_{ref}=n_{ref}^T(p_k^{ref}-o_k)$，则物理道路区间为 $[l_{ref}+\delta^{min},l_{ref}+\delta^{max}]$。对编队虚拟线不做车身四角包络，只使用后轴参考点作单点查询。

#### 7.7.3 车道保持和越界恢复

当没有 EUDM 决策、EUDM 允许跨车道，或没有有效地图车道时，运动区间等于道路区间。否则，将后轴参考点约束在车道线内。设起点实际横向位置为 $l_{ego}$，第 $k$ 步相对车道的基础上、下界为 $l_{lane}^{max},l_{lane}^{min}$，保留比例为：

$$
\eta_k=1-\operatorname{clamp}\left(\frac{k\Delta t}{3},0,1\right).
$$

起点已经越出车道线的部分以 $\eta_k$ 线性衰减，然后再与物理道路区间取交集。

物理道路起点越界的恢复量只在 $k=0$ 计算一次。设初始左/右越界量为向量 $e_0$，则第 $k$ 步允许的额外空间为：

$$
e_k=e_0\left[1-\tau_k^2(3-2\tau_k)\right],\qquad
\tau_k=\operatorname{clamp}\left(\frac{s_k}{\max(2v_0,\,15)},0,1\right),
$$

$s_k$ 为种子走到第 $k$ 步的路程，$v_0$ 为起点车速。卡车横向只能靠往前开才挪得动，按时间收回在起步时会要求几米内挪回去，做不到就全拒（L4-41502）；7.5 m/s 以上等于按 2 s 收回。该 smoothstep 恢复的首尾斜率为 0，避免起点立即产生横向跳变。未来参考轨迹的越界不会增加 $e_k$。

#### 7.7.4 道路半平面及与障碍物的冲突处理

障碍物墙先于道路墙构建。对障碍物墙 $h:n_h^Tx\ge b_h$，计算它与道路法向的贴合度 $a=n_h^Tn_{ref}$。仅当 $|a|\ge0.9$ 时认为该墙主要表示横向让行，并将它换算为过 $o_k$ 的横向坐标：

$$
l_h=\frac{b_h-n_h^To_k}{a}.
$$

$a>0$ 时 $l_h$ 是障碍物要求的下界，$a<0$ 时是上界。车道线属于偏好，因此它可向障碍物要求的位置退让；但退让后仍被物理道路区间截断，不能将参考点推出路沿。退让量受避让上限截断；边界不来自地图车道（如无车道线时的编队虚拟车道）时不截断：虚拟车道跟着领航车线走，领航车变道时它会挪进旁边车道，不能用它把自车挤向障碍物。

避让上限按每步参考点所在的车道算，不比种子更紧。种子出上限超过 0.2 m 的一侧，从那一步起停用该侧上限、只留路沿，和车道线、路沿的停用同一口径。跟领航车换道时自车起点还在原车道、离领航车所在车道的上限好几米，第 0 步就停用；否则上限正好卡在种子上，解比种子晚一点往左就越界，求解跑满迭代、舒适度代价高，输给车道保持候选，变道一直起不了步。每步边界在 `BuildStepConstraints` 里只算一次，判绕行侧别和路沿半平面共用这一份。

若退让后的运动区间 $[l_{min},l_{max}]$ 为空，将上下界同时折叠到中点，保证 z-update 仍有单点可投影。物理道路区间也单独检查；若其为空，同样折叠到中点，并在来自地图车道时累加 `road_too_narrow_steps` 诊断量。

最终两条道路半平面为：

$$
n_{ref}^Tp\ge n_{ref}^To_k+l_{min},\qquad
-n_{ref}^Tp\ge -n_{ref}^To_k-l_{max}.
$$

它们的放松下界与自身相同，后续 `RelaxInfeasibleSteps()` 不会改动道路墙。

#### 7.7.5 真实硬边界

EM 给的道路边界点带类型，路沿、护栏、自然边界、沟是硬边界，领航车压过也不放；无边界、虚拟边界是软边界，仍走上面的宽度逻辑（只有编队虚拟线时，领航车压过的软边界处不收）。

硬边界不再换成"参考线 s 处的宽度"：最近距离宽度在分流鼻、连接段这类和车道不平行的地方会往后投出假约束，而且按种子一次线性化后，输出减速、横移就失真。现在直接用折线：

- Provider 把本帧左右边界折线（局部系，点按道路方向排，每点带类型）挂到所有参考线上。左边界路在右手，右边界路在左手，不按车头判方向。EM 的点序有时一段段倒着走、和正向段重合，落在倒走段上路内外会判反（L4-41507），所以比上一段往回走超过 1 m 的点丢掉；拐角、横穿车道的连接段不往回走，不受影响。
- 规划起点（后轴）按几何（不分类型）已在某侧折线外面时，这一侧本帧不用：掉头从豁口（虚拟段）出去后 EM 还给原来那条路，不能把车往回拉（L4-40979）。只有车角压线、后轴还在路内时照常收回。
- 每步取牵引车四角，找每侧折线上的最近点，最近点所在线段两端都是硬类型才建约束：路沿接虚拟边界的那段整段按虚拟算，路沿只到最后一个路沿点，不往路口开口里伸（L4-41306）。最近点在线段中间用线段法向；在中间拐点上，路内按到拐点的距离、路外按两侧法向平分线；在折线两端以外只按到端点的距离，不拿延长线判出界。
- 约束 $n^T(p+o)\ge n^Tq+d_h$（$o$ 为该步航向下的角点偏移），对后轴是线性的。间距 $d_h$ 按起点车速取：1 m/s 以下 0.3 m，7 m/s 以上 0.5 m，中间线性；低速时让开锥桶又要离路沿 0.5 m 常常放不下，车停在锥桶前不走（L4-41503）。离边界超过 5 m 不建。起点车角已越界的量按 7.7.3 的 smoothstep 放开。
- ADMM 前 10 轮每轮结束按当前轨迹重建这组半平面，之后固定；收敛判断看全程的硬边界越界。
- 种子压硬边界时先整形：每步按横向量算要挪多少，再向前后 2 s 线性摊开，种子提前慢慢靠进来，跟踪代价不再往外拽。

### 7.8 POCS 状态投影

ADMM 状态投影先构造：

![POCS 循环投影到道路与障碍物半平面的交集](images/constraint_projection_pocs.png)

*图 7-4　POCS 依次修正每条被违反的半平面，逐步进入共同可行区。*

$$
q_k=\hat x_k+\lambda_k^x/\sigma.
$$

每条约束统一写成 $n_j^Tp\ge b_j$。如果当前点违反某条半平面，就做单墙精确欧式投影：

$$
p\leftarrow p+(b_j-n_j^Tp)n_j.
$$

所有墙最多循环 8 轮；某一轮中最大的投影修正量不超过 $10^{-4}$ m 时提前停止。最后一轮修正后重新计算真实残余违反量：

$$
r_k^{hp}=\max_j\left(b_j-n_j^Tp_k,0\right).
$$

$r_k^{hp}>10^{-3}$ m 的步记为不可行步，并统计 `infeasible_steps` 和全时域最大残差 `worst_infeasibility`。POCS 得到的是半平面交集中的一个可行点，不保证是相对原始点的全局最近点；对 ADMM 的 z-update，其主要作用是稳定地将状态拉回凸可行集。

二维位置投影后，同一个 `ProjectState()` 还会处理其余状态：速度限幅到 $[0,30]$ m/s；航向相对参考航向的偏差限幅到 $\pm\pi/10$；相邻时刻航向变化上限取自行车模型转向极限 $v_{k-1}^{ref}\Delta t\kappa_{max}$ 与参考航向变化量 1.2 倍的较大值。$z_0^x$ 始终强制等于固定初始状态，避免 $\lambda_0^x$ 累积发散。

### 7.9 输出轨迹的几何硬验收

ADMM 半平面是基于候选参考航向一次构建的，且约束直接作用于 $z$，因此 Solver 不把“投影收敛”直接等价为“输出安全”。控制限幅并重积分得到最终 $X$ 后，执行两类独立硬验收。

#### 7.9.1 障碍物穿透验收

按最终输出状态的每步航向和速度重建 $E_k^{full}$ 与 $E_k^{geo}$，再与同步障碍物轮廓重新作 Minkowski 和。此时不复用按参考航向缓存的多边形。

- `full` 穿透量用于安全余量诊断；如果 `full` 无穿透，可直接跳过同步 `geo` 构造。
- `geo` 穿透量表示物理车身重叠；全时域最大值超过 0.02 m 时拒绝该候选。
- 尺寸错误或非有限状态按无穷大穿透处理并直接拒绝；单个障碍物的轮廓退化或预测尺寸错误则与建墙阶段一致，跳过该障碍物。

为补偿建墙时按 $X^{ref}$ 剪枝而优化解 $X$ 偏离参考的情况，迭代期间的 `MaxPenetration()` 和出口验收都使用障碍物与自车外接半径和做二次检查；若原来被剪枝的某步对当前解已经可达，则现场补建该步碰撞多边形。

#### 7.9.2 道路边界验收

对每步输出后轴点 $p_k$，计算 $s_k=n_k^Tp_k$，并分别与建墙阶段缓存的运动区间 $[b_k^{lane,lo},b_k^{lane,hi}]$ 和物理道路区间 $[b_k^{road,lo},b_k^{road,hi}]$ 比较：

$$
\begin{aligned}
v_k^{lane}&=\max(b_k^{lane,lo}-s_k,\ s_k-b_k^{lane,hi},\ 0),\\
v_k^{road}&=\max(b_k^{road,lo}-s_k,\ s_k-b_k^{road,hi},\ 0).
\end{aligned}
$$

只有 `road_from_map=true` 的 $v_k^{road}$ 是硬安全量，其全时域最大值超过 0.2 m 时拒绝候选。车道边界或编队虚拟线越界超过 0.2 m 只设置 `lane_exceeded` 诊断，不拒绝候选。

硬边界按输出每步的车身四角对真实折线量（7.7.5），不扣种子越界。前 3 s 内车身越过边界本身（缺口超过间距 $d_h$）才拒，3 s 以后只约束不拒。

输出航向可能与建墙时的种子航向不同。实现按牵引车前后伸出、半车宽和车身与道路夹角，重新计算车身左右法向伸出，得到 `heading_extra` 作为线性化误差诊断。当前代码不用 `heading_extra` 单独拒绝候选。边界数据缺失、尺寸错误或非有限状态均按无穷大越界处理并拒绝。

## 8. ADMM-iLQR 求解器

![MCTO ADMM-iLQR 双层求解流程：外层 ADMM 嵌套内层 iLQR](images/mcto_admm_ilqr_flow.svg)

*图 8-1　ADMM-iLQR 双层求解框架。紫色区域是内层 iLQR 原始变量更新，橙色区域是外层 ADMM 一致性迭代。*

### 8.1 初始化

每条候选独立完成：

1. 验证参考状态数量等于 $N+1$，并强制 $x_0^{ref}=x_0$。
2. 根据 `enable_warm_start` 选择 EUDM 控制初值或全零控制。
3. 从 $x_0$ 用非线性模型前推得到动力学自洽的 $X$。
4. 令 $z_x=X,z_u=U,\lambda_x=0,\lambda_u=0$，$\sigma$ 恢复配置初值。
5. 按候选 EUDM 推演收集障碍物，并以 $X^{ref}$ 为基准一次性构建全时域半平面。
6. 种子压到挤压车的墙时，把 $X^{ref}$ 各步投到这些墙内（只改位置，航向按相邻点重算，速度不变），再朝新种子前方 2 s 的点预瞄打方向，重新前推热启动并重置 $z_x,z_u$。种子往它身上走时，ADMM 从原种子拉不回这么远。

### 8.2 iLQR 原始变量更新

每轮 ADMM 内最多执行 `max_ilqr_iter` 轮 iLQR：

1. 在当前 $X,U$ 上线性化动力学，计算目标函数梯度和 Hessian 近似。
2. 从终点向起点反向传播，构造 $Q_x,Q_u,Q_{xx},Q_{uu},Q_{ux}$。
3. 对 $Q_{uu}$ 执行 LLT 分解；非正定时将特征值提升到 $10^{-6}$ 再分解。
4. 计算反馈增益与前馈项：

$$
K_k=-Q_{uu}^{-1}Q_{ux},\qquad d_k=-Q_{uu}^{-1}Q_u.
$$

若 $d_k$ 的转角分量超出这一步的界 $[\underline\delta_k,\overline\delta_k]-\delta_k$（幅值与速率上限的交集，速率按名义上一步 $\delta_{k-1}$ 算），就把它钉在越过的那一侧界上 $\delta^*$，转角那一行反馈清零，加速度在转角钉住的条件下重解：

$$
d_k^{a}=-\frac{Q_u^{a}+Q_{uu}^{a\delta}\delta^*}{Q_{uu}^{aa}},\qquad K_k^{a}=-\frac{Q_{ux}^{a}}{Q_{uu}^{aa}},\qquad K_k^{\delta}=0.
$$

值函数用对任意 $K_k,d_k$ 都成立的形式：

$$
V_x=Q_x+K_k^\top(Q_{uu}d_k+Q_u)+Q_{ux}^\top d_k,\qquad V_{xx}=Q_{xx}+K_k^\top(Q_{uu}K_k+Q_{ux})+Q_{ux}^\top K_k.
$$

没有转角钉住时它化简为无约束形式。不这样处理时，反推以为转角能随意改，前推一截断代价就降不下来：领航车急变道时种子打方向远超速率上限，线搜索连续失败，输出停在“种子转角截断后前推”的初值上，大幅回打被拖最久，冲过领航车线 0.5–0.9 m（L4-37369）。加速度上下限仍只在前推截断，不改变纵向结果。

5. 前向传播使用：

$$
u_k^{new}=u_k+\alpha d_k+K_k(x_k^{new}-x_k),
$$

并在 $\alpha=1,0.5,0.25,\ldots$ 上线搜索。当前接受条件是 $J_{new}<1.05J_{old}$，因此允许小于 5% 的短暂代价增长；当 $\alpha\le0.1$ 仍未接受时，结束当前 ADMM 轮的 iLQR 内迭代。

iLQR 内循环的提前停止要同时满足：

$$
|J_{new}-J_{old}|<tol_{iLQR},
$$

$$
\sum_{k=0}^{N-1}\|u_k^{new}-u_k^{old}\|<tol_{iLQR}.
$$

### 8.3 过松弛和约束投影

iLQR 更新后对原始变量做过松弛：

$$
\hat X=\alpha_{or}X+(1-\alpha_{or})z_x^{old},
$$

$$
\hat U=\alpha_{or}U+(1-\alpha_{or})z_u^{old}.
$$

$\alpha_{or}$ 要求在 $(0,2)$ 内，越界时回退为 1.0。$\hat X_0$ 始终强制等于 $X_0$。

然后更新：

$$
z_u=\Pi_{\mathcal U}(\hat U+\lambda_u/\sigma),
$$

$$
z_x=\Pi_{\mathcal X}(\hat X+\lambda_x/\sigma).
$$

$\Pi_{\mathcal U}$ 是控制 Box 限幅；$\Pi_{\mathcal X}$ 依次完成 $xy$ 半平面投影、速度和航向限幅。

### 8.4 对偶更新

理论更新为：

$$
\lambda_x\leftarrow\lambda_x+\sigma(\hat X-z_x),
\qquad
\lambda_u\leftarrow\lambda_u+\sigma(\hat U-z_u).
$$

当前循环实际更新 `lambda_x[1..N]` 和 `lambda_u[1..N-1]`；`lambda_x[0]` 因初始状态是硬边界而保持为零，`lambda_u[0]` 也在当前循环范围之外。投影和对偶更新均使用过松弛变量，避免两步口径不一致造成对偶漂移。

### 8.5 收敛与罚参数调整

当前原始残差按时域平均：

$$
r_p=\frac1N\sum_{k=0}^{N-1}\|U_k-z_k^u\|
+\frac1{N+1}\sum_{k=0}^{N}\|X_k-z_k^x\|.
$$

同时监测原始状态 $X$ 对已建障碍物墙（含退让后的偏置）的最大越界量 $w_{max}=\max_{k,j}\max(0,b_{kj}-n_{kj}^Tx_k)$。收敛需满足：

- $r_p<tol_{ADMM}$；并且
- $w_{max}\le0.01$ m，或越墙量已连续 3 轮几乎没有进展。

带安全余量碰撞多边形的穿透 $p_{max}$ 只作诊断：并排墙只要求 1 m 净距，而完整余量随车速可到 1.4 m，$p_{max}$ 降不到 0，拿它判收敛只能等停滞退出。

当前收敛判据没有计算标准 ADMM 对偶残差 $\sigma\|z^k-z^{k-1}\|$，而是使用上述原始残差与穿透停滞联合判定。原始残差使用 $X,U$ 与新 $z$ 的差，不是过松弛后的 $\hat X,\hat U$。

越墙进展阈值为 0.01 m。“越墙停滞”只用于避免继续空转，不等于候选安全；出口还必须通过物理车身硬验收。

当 `enable_adjust_sigma=true`时，若越墙量大于 0.01 m 且出现停滞，$\sigma$ 最多翻倍，上限 200；未缩放对偶变量 $\lambda$ 按同比例放大。当前量产配置关闭该功能。

### 8.6 Solver 出口验收

ADMM 的约束作用在 $z$ 上，原始轨迹 $X,U$ 在未完全收敛时可能越界。因此 Solver 输出前执行：

1. 将所有 $U$ 强制限幅到控制边界。
2. 从固定 $X_0$ 用限幅后 $U$ 重新前推，保证输出与动力学自洽。
3. 检查地图物理道路越界。越界量 $>0.2$ m 拒绝候选；车道或编队虚拟线越界只记录诊断。
4. 按输出 $X$ 的每步航向和速度重建自车轮廓，重算与障碍物的 `full` 和 `geo` 穿透。纯车身穿透 $>0.02$ m 拒绝候选。
5. 数据尺寸错误、非有限数或约束数据异常均按不安全处理。

## 9. 候选轨迹评估

### 9.1 评估入口和有效性检查

只有 Solver 出口验收通过的候选才进入 `TrajectoryEvaluator`。评估前再做轨迹运动形态检查：

- 轨迹非空。
- 相对首点航向的偏差不超过 $3\pi/4$，避免车辆整体调头向后。
- 相邻点航向变化不超过 $\pi/4$。
- 速度不低于 $-1$ m/s。正常 Solver 动力学已将速度截到 0，该项属于异常守卫。
- 每段位移在当前航向上的前向投影不小于 $-0.05$ m。

代码中保留了 `CheckCollision()` 的 Box 碰撞检查实现，但 `Evaluate()` 中的调用当前被注释。硬碰撞拒绝主要由 Solver 出口的 Minkowski 纯车身验收完成。

### 9.2 评估障碍物与预测口径

默认 `evaluator_use_eudm_prediction=true`，每条候选使用自己的 EUDM 障碍物推演。评估只要求 EUDM 推演覆盖到 $0.7N\Delta t$，超过 70% 时域的采样固定使用 70% 处位姿。安全代价本身也只计算前 70% 时域，以限制远期预测不确定性的影响。

后方障碍物只在有 EUDM 交互推演时参与评估，因为原始匀速预测不知道自车的行为反应，容易构造不真实的追尾。其余过滤包括远横向障碍物、部分已在后方的非当前车道障碍物和远距离对向交通参与者。

### 9.3 当前实际生效的总代价

当前总代价为：

$$
J_{eval}=w_sJ_{safety}+w_pJ_{progress}+J_{comfort}
+w_eJ_{eudm}+w_fJ_{platoon}+J_{leave}.
$$

`J_comfort` 内部已分别乘以加速度、转角、纵向 jerk 和横向转角变化率权重，外层不再乘统一舒适权重。总代价最小的候选被选中。

#### 安全代价

评估器用牵引车 Box 和障碍物 Box 计算纵横向间隙 $d_{lon},d_{lat}$。仅当两者同时低于阈值时累加：

$$
J_{safety}+=
\frac{D_{lon}-d_{lon}}{D_{lon}}
\frac{D_{lat}-d_{lat}}{D_{lat}}
\gamma^{\lfloor k/10\rfloor}.
$$

OCC 不进入评估器的软安全代价，其硬安全由求解器约束与出口验收处理。

#### 效率与目标速度代价

$$
J_{progress}=-\|p_N-p_0\|+
w_v\frac1{N+1}\sum_{k=0}^{N}(v_k-v_{target})^2
\gamma^{\lfloor(N+1-k)/10\rfloor}.
$$

第一项使用首末点直线位移，不是沿轨迹累计弧长。目标速度默认是入参参考线巡航速度；存在有效编队领航车参考线且队长速度有效时，取巡航速度与队长速度的较小值。

#### 舒适性代价

$$
\begin{aligned}
J_{comfort}={}&\sum_{k=0}^{N-1}\gamma^{\lfloor k/10\rfloor}
(w_a a_k^2+w_\delta\delta_k^2)\\
&+\sum_{k=1}^{N-1}\gamma^{\lfloor k/10\rfloor}
\left[w_{j_a}\left(\frac{a_k-a_{k-1}}{\Delta t}\right)^2
+w_{j_\delta}\left(\frac{\delta_k-\delta_{k-1}}{\Delta t}\right)^2\right].
\end{aligned}
$$

评估器中的“横向 jerk”实际是前轮转角的时间差分，不是车身横向加速度的二阶导数。

#### EUDM 偏好代价

以本帧候选中的最小 EUDM 代价 $c_{min}$ 为基准：

$$
J_{eudm}=\operatorname{clamp}(c-c_{min},0,30).
$$

该项保留上层交互式决策对候选的相对偏好，又通过 30 的上限避免其完全压过 MCTO 重新计算的安全与可行性代价。

#### 编队跟随代价

若存在队长参考线，将候选轨迹投影到该参考线，对超出 0.3 m 死区的横向偏差平方累加，单点误差截到 3 m。权重由近及远增大，并除以权重和归一化，使代价不随 horizon 和折扣因子漂移。

#### 离开领航车线门槛

领航车有效、没在变道、和自车同一条车道时，车道中心线和领航车线只差领航车偏离车道中心的那一点（匝道上实测 1.2–1.5 m）。两类候选的 EUDM 种子速度稍有差别，$J_{progress}$ 就能互相反超，轨迹在两条线之间横跳。此时若上一帧选的是领航车线，换到其他线的候选加 $J_{leave}=60$，约等于同车道两类候选 Progress 能差出的量（种子差 1 m/s，6 s 后终点差 4–5 m）；从别的线切回领航车线不加。

### 9.4 已配置但当前未纳入总代价的项

以下函数和权重仍在代码/配置中保留，但 `EvaluateSingleTrajectory()` 中的调用被注释，不影响当前选优结果：

| 配置权重 | 保留代价 |
| --- | --- |
| `consistency` | 目标车道相对上帧和当前车道的顺序差 |
| `lateral_consistency` | 候选横向序列与上帧最优轨迹平移后的差异 |
| `reference_deviation` | 候选车道与基准参考线的车道序差和断头路惩罚 |
| `traj_deviation` | 候选轨迹对目标参考线的横向偏差 |
| `illegal_lane_change` | 实/虚线、逆向车道等非法变道惩罚 |

因此，调整上表权重在当前版本中不会改变选轨结果。`last_best_lane_id_` 和 `last_lateral_` 仍被维护，但只有重新启用对应代价后才会参与评分。

## 10. 轨迹输出与降级

### 10.1 PathData 生成

`GetOptimizedTrajectory()` 要求 `states.size()==controls.size()+1`。路径输出规则为：

- 第 0 点的 $\kappa$ 和 $d\kappa$ 直接取 Planning 起点，不依赖已关闭的 PathOptimizer。
- 中间点由控制转角换算 $\kappa_i=\tan\delta_i/L$。
- 末点没有对应控制，复用前一点曲率。
- $s$ 按相邻 $xy$ 点的欧式距离累加。
- 回填后调用 `PathData::UpdatePlannedPath()` 补齐路径属性。

### 10.2 SpeedData 生成

- $t_i=i\Delta t$，$s_i$ 与 PlannedPath 同步，$v_i$ 取优化状态。
- 起点加速度取 $u_0.a$，`da=0`。
- 中间点加速度取对应控制，$da_i=(a_i-a_{i-1})/\Delta t$。
- 末点复用前一 SpeedPoint 的 $a$ 和 $da$。

代码还保留“当速度低于 -0.05 m/s 时冻结后续路径/速度”的防护。正常情况下自行车模型已将速度截到 0，该分支是兜底守卫。

### 10.3 上帧轨迹复用

当无 EUDM 候选或所有 Solver 失败时：

1. 连续降级计数加 1。
2. 按存缓存时和当帧的定位差，把上帧轨迹换到当帧车体系（UTM 坐标不换）。规划坐标每帧都是当帧车体系，不换的话轨迹粘着车头转，弯道里每帧甩出去一截。
3. 丢弃上帧轨迹头部 1 个状态和 1 个控制，对应默认 0.1 s 规划周期。
4. 控制尾部复用最后一个控制补到 $N$。
5. 状态尾部用自行车模型积分补到 $N+1$。
6. 清空评估器的上帧横向一致性基准，避免降级轨迹继续影响后续正常选优。

最多连续复用 5 帧。第 6 帧或缓存尺寸不足时清空缓存并转紧急停车。正常选出新候选后缓存被更新，连续降级计数清零。

### 10.4 紧急停车轨迹

紧急停车轨迹时长固定为 8 s，步长仍为 MCTO `time_step`。期望减速度幅值是舒适纵向加速度下界绝对值的一半：

$$
a_{des}=-\frac12|FLAGS\_comfortable\_longitudinal\_acceleration\_lower\_bound|.
$$

纵向使用舒适加速度上下界和 jerk 上下界限制加速度变化。横向使用带参考曲率前馈的 Pure Pursuit 跟踪参考线，再依次限制横向加速度、横向 jerk、前轮转角速率和前轮转角。速度低于 0.1 m/s 时期望加速度置零；停稳后复制停车状态填满剩余时域。

该降级是轨迹生成策略，不会调用 `MakeStopDecision()` 或 `MakeStopDecisionForRightTurn()` 创建虚拟停车墙。后两个函数当前在 MCTO 内没有调用点，不属于当前主流程。

## 11. 参数配置

参数层级由 `MultiCandiTrajOptimizerConfig` 统一承载：`trajectory_weights` 描述 Solver 目标函数，`evaluate_weights` 描述候选评估，`admm_ilqr_solver_config` 描述迭代器，`constraint_config` 描述障碍物安全余量，`idm_configs` 和 `pure_pursuit_configs` 是控制器子配置。当前有效值来自 `planning.pb.txt` 默认配置与 Platoon Stage 的自定义合并结果。

### 11.1 时域与 Solver 配置

| 参数 | 当前值 | 含义 |
| --- | ---: | --- |
| `enabled` | Stage 覆盖为 `true` | 是否执行 MCTO |
| `time_step` | 0.1 s | 离散步长 |
| `horizon` | 60 | 控制段数，正常规划时域 6 s |
| `max_admm_iter` | 20 | ADMM 最大迭代次数 |
| `sigma` | 10.0 | ADMM 初始罚参数 |
| `tol_admm` | 0.1 | ADMM 平均原始残差阈值 |
| `alpha_or` | 1.5 | ADMM 过松弛系数 |
| `enable_adjust_sigma` | `false` | 是否在穿透停滞时增大 $\sigma$ |
| `max_ilqr_iter` | 50 | 每轮 ADMM 内 iLQR 最大迭代数 |
| `ilqr_tol` | 0.1 | iLQR 代价和控制变化的双阈值 |
| `enable_warm_start` | `true` | 是否使用 EUDM 控制作为本帧初值 |
| `evaluator_use_eudm_prediction` | `true`（proto 默认） | 评估器是否使用候选级 EUDM 障碍物推演 |

### 11.2 轨迹优化权重

| 权重 | 当前值 | 对应项 |
| --- | ---: | --- |
| `x` / `y` / `theta` / `vel` | 0.1 / 0.1 / 0.0 / 1.0 | 阶段状态跟踪，其中 $x,y$ 还会被动态调度 |
| `acc` / `steer` | 0.5 / 500.0 | 控制量幅值，`steer` 还会被动态调度 |
| `x_terminal` / `y_terminal` / `theta_terminal` / `vel_terminal` | 0.1 / 0.1 / 0.0 / 1.0 | 终端状态跟踪 |
| `delta_acc` / `delta_steer` | 5.0 / 1500.0 | 相邻控制变化率，`delta_steer` 还会被动态调度 |
| `consistency` / `consistency_time` | 30.0 / 3.0 s | 帧间一致性：向上一帧轨迹拉的权重倍数和作用时长，见 5.2 |

### 11.3 轨迹评估权重

| 参数 | 当前值 | 状态 |
| --- | ---: | --- |
| `safety` | 2.0 | 生效 |
| `progress` | 10.0 | 生效 |
| `ref_vel` | 0.6 | 生效，在 `progress` 子项内 |
| `acc` / `steer` | 0.1 / 10.0 | 生效，在 `comfort` 子项内 |
| `jerk_lon` / `jerk_lat` | 0.1 / 1.0 | 生效，在 `comfort` 子项内 |
| `lon_safe_distance_thres` / `lat_safe_distance_thres` | 10.0 m / 1.0 m | 生效，软安全代价阈值 |
| `discount_factor` | 0.9 | 生效 |
| `eudm_preference` | 3.0 | 生效 |
| `platoon_follow` | 40.0 | 生效 |
| `consistency` | 300.0 | 当前未纳入总代价 |
| `reference_deviation` | 300.0 | 当前未纳入总代价 |
| `traj_deviation` | 80.0 | 当前未纳入总代价 |
| `illegal_lane_change` | 100.0 | 当前未纳入总代价 |
| `lateral_consistency` | 30.0 | 当前未纳入总代价 |

### 11.4 约束与降级配置

| 参数 | 当前值 | 含义 |
| --- | ---: | --- |
| `constraint_config.lon_safety_margin` | 2.0 m | 30 km/h 及以上的普通障碍物前向安全余量 |
| `constraint_config.lat_safety_margin` | 1.0 m | 30 km/h 以下的普通障碍物横向安全余量 |
| `pure_pursuit_configs.lookahead_dist_ratio` | 1.0 s | 紧急停车 Pure Pursuit 速度前视系数 |
| `pure_pursuit_configs.min_lookahead_dist` | 5.0 m | 紧急停车 Pure Pursuit 最小前视距离 |
| `idm_configs.acceleration_exponent` | 4.0 | MCTO 当前未直接使用 |
| `idm_configs.lead_acc_feedforward_gain` | 0.5 | MCTO 当前未直接使用 |

### 11.5 主要硬编码阈值

| 阈值 | 数值 | 用途 |
| --- | ---: | --- |
| EUDM 起点最大偏差 | 2.0 m | 过滤非本帧或异常 future |
| EUDM 最小时域覆盖 | 80% | 决定是否允许短尾补齐 |
| 障碍物建墙冲突范围 | 3.0 m | 逐步碰撞多边形剪枝/建墙 |
| 冲突死区 | 0.05 m | 判定参考轨迹穿透 |
| 物理车身允许重叠 | 0.02 m | Solver 出口障碍物硬拒绝 |
| 地图道路边界构建缓冲 | 0.2 m | 构建四角道路可行区间时向内收紧 |
| 出口道路越界拒绝阈值 | 0.2 m | 相对上述已收紧边界的进一步越界量；超过则拒绝 |
| 后部硬间距 | 0.5 m | 障碍物纵向放松下界 |
| 硬边界（路沿/护栏）间距 | 0.3 m（≤1 m/s）→ 0.5 m（≥7 m/s） | 按起点车速线性，路宽层仍为 0.3 m |
| 车道起点恢复时间 / 道路起点恢复路程 | 3.0 s / max(2 s × 起点车速, 15 m) | 允许从已有越界平滑回收 |
| 普通车辆最小尺寸 | 4.5 m × 1.8 m | 防止感知车辆尺寸偏小 |
| OCC 静止速度 | 0.5 m/s | 超过则不进入 OCC 约束 |
| 评估有效时域 | 70% | 抑制远期预测不确定性 |
| 上帧轨迹最大连续复用 | 5 帧 | 超过后紧急停车 |
| 紧急停车时域 | 8.0 s | 降级轨迹长度 |

### 11.6 外部 gflag 和车型参数

MCTO 还依赖以下非 TaskConfig 参数：

- `FLAGS_longitudinal_acceleration_lower_bound`。
- `FLAGS_comfortable_longitudinal_acceleration_upper_bound/lower_bound`。
- `FLAGS_longitudinal_jerk_upper_bound/lower_bound`。
- `FLAGS_lateral_acceleration_bound`。
- `FLAGS_lateral_jerk_bound`。
- `FLAGS_longitudinal_range_oncoming_vehicle`。
- 牵引车长、宽、后轴至中心偏移、轴距、转向比、最大方向盘角度/速率。
- 挂车尺寸、铰接点几何和挂车是否连接。
- `TruckStateProvider::GetMaxAcceleration()` 返回的当前加速能力。

## 12. 并行性、性能与复杂度

### 12.1 候选级并行

`SolveCandidates()` 为每条候选提交一个线程池任务。每个任务都拥有独立的 Solver、CostFunction、ConstraintProjection 和 ADMM 工作区，结果写入按索引预分配的状态/控制容器。主线程等待所有 future 后，按原始候选顺序收集成功结果。

所有 Solver 只读同一 `Frame` 和各自的 `ReferenceLineInfo`。该设计依赖求解期间这些共享对象不被并发修改。

### 12.2 主要复杂度

设候选数为 $C$，时域步数为 $N$，筛选后障碍物数为 $M$，每个轮廓平均顶点数为 $V$：

- 候选构造：$O(CN)$。
- 碰撞多边形构造：未剪枝上界约为 $O(MNV)$，实际由整体相关性、逐步外接圆和静态复用降低。
- ADMM-iLQR：单候选主要为 $O(I_{ADMM}I_{iLQR}N)$，状态/控制维数固定为 4/2。
- 评估：$O(CMN)$，只处理前 70% 时域的障碍物安全代价。

### 12.3 已实现的性能优化

- 按动作序列去除重复候选。
- 候选级并行求解。
- 障碍物整体相关性筛选和逐步外接圆剪枝。
- 静态障碍物在位姿、自车航向和后伸出近似不变时复用碰撞多边形。
- 规范化凸多边形的 Minkowski 和采用线性边归并，并复用 vector 容量。
- 每步半平面在 ADMM 外构建一次，内循环只做低维点积和 POCS。
- 轨迹横向投影在评估候选内只计算一次，供多个保留代价复用。

MCTO 在 `Process()` 内分别记录 prepare、build、solve、eval 和 total 耗时，Stage 也会在 `latency_stats.task_stats` 中记录整个 Task 耗时。

## 13. 实现边界与注意事项

1. **当前只使用第 0 个 realized scenario。** future 如果携带多个观测分支，MCTO 不做概率期望或最坏情形求解。
2. **优化器追踪参考与决策评估分层。** Solver 最小化对单条 EUDM 轨迹的偏离，Evaluator 才在多条可行轨迹之间做安全/效率/偏好权衡。
3. **评估不覆盖全时域碰撞。** 软安全代价仅覆盖 70% 时域；Solver 硬验收仍覆盖完整 horizon。
4. **不要把配置字段存在解读为逻辑已生效。** `idm_configs`、多个一致性/偏离/非法变道权重当前不进入主流程。
5. **保留函数不等于当前行为。** `MakeStopDecision()`、`MakeStopDecisionForRightTurn()` 和 Evaluator `CheckCollision()` 当前无生效调用。
6. **规划周期假设。** 上帧轨迹降级固定平移 1 点，注释明确假设规划周期和 `time_step` 同为 0.1 s。如果两者分离，需改为按实际时间重采样。
7. **并行读假设。** 多 Solver 并行期间只能读 `Frame`、`ReferenceLineInfo`、`LeadVehicle` 等共享状态。
8. **候选目标参考线与输出容器不同。** 当前最优轨迹始终回填入参 `reference_line_info`，评审跨车道候选时需意识到这一数据归属。
9. **全局 ConstraintChecker 当前未在 Stage 中生效。** `Stage::ProcessTaskOnReferenceLine()` 中的 `ConstraintChecker::ValidTrajectroy()` 调用被注释，MCTO 自身出口验收因此是重要安全门槛。

## 14. 验证建议

### 14.1 单元验证

已有 `collision_polygon_test.cc` 覆盖主要凸多边形基础能力，包括 Minkowski 碰撞等价性、轮廓旋转/平移、最近点、循环半平面投影和退化多边形。

建议持续覆盖：

- EUDM 时间重采样的 $\pm\pi$ 航向跨越、时域 80% 边界和尾部补齐。
- 动作序列去重与备份 future 触发。
- EUDM 跨车道映射与队长变道路径。
- 障碍物筛选的领航车、follow/stop/ignore、后车 EUDM 推演和 OCC 去重。
- 路沿、车道偏好和障碍物墙冲突时的优先级。
- ADMM 过松弛越界、穿透停滞、$\sigma$ 调整和出口重积分。
- 评估项启停状态与总代价手算对齐。
- 上帧轨迹复用第 5/6 帧边界和紧急停车尺寸契约。

### 14.2 回放与验收指标

建议用包含以下场景的 ebag 执行 Planning 回放：

- 编队直线/弯道跟随，队长轨迹与车道中心线不一致。
- 队长变道、自车跟随变道和车道线跨越。
- 前方低速车、侧方切入车和可超车空间。
- 静态 OCC、窄路、弯道路沿和起点已压线/越界。
- EUDM 单帧丢失、连续 5 帧丢失和第 6 帧转紧急停车。

重点观测：

- `prepare/build/solve/eval/total` 分段耗时及候选数。
- 每候选 ADMM 迭代数、原始残差、最大 $xy$ 残差、穿透、$\sigma$ 和求解耗时。
- `infeasible_steps`、`worst_infeasibility`、`road_too_narrow_steps`、路沿/车道越界和车身穿透。
- 评估器各生效子代价与最终选中结果。
- 输出 PathData/SpeedData 数量一致性、起点连续性、控制限幅和降级轨迹连续性。

## 15. 代码与配置索引

| 内容 | 路径 |
| --- | --- |
| Task 主流程 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.{h,cc}` |
| EUDM 时间适配 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.{h,cc}` |
| 数据结构 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/types.h` |
| ADMM-iLQR | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.{h,cc}` |
| 运动学模型 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/solver/bicycle_model.h` |
| 目标函数 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/solver/cost_function.{h,cc}` |
| 约束编排 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.{h,cc}` |
| 障碍物筛选 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.{h,cc}` |
| 自车轮廓 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.{h,cc}` |
| 碰撞多边形/POCS | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.{h,cc}` |
| 轨迹评估 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.{h,cc}` |
| 紧急停车横向跟踪 | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.{h,cc}` |
| Task proto | `modules/common/proto/planning/planning_task_config.proto` |
| EUDM proto | `modules/common/proto/planning/eudm.proto` |
| 默认参数 | `modules/configs/planning/planning.pb.txt` |
| 当前 Stage 启用配置 | `modules/configs/planning/scenarios/platoon_scenario_config.pb.txt` |
