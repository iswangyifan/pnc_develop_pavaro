# 设计文档 — ConstraintProjection 空间约束投影（碰撞多边形 + 安全半平面）

> 模块路径：`modules/planning/tasks/optimizers/multi_candi_traj_optimizer/`
> 主要文件：`constraint/constraint_projection.{h,cc}`、`constraint/collision_polygon.{h,cc}`、`solver/admm_ilqr_solver.{h,cc}`、`types.h`
> 配图生成脚本：[images/gen_halfplane_figs.py](images/gen_halfplane_figs.py)
> 参考论文：
> - 港科大 2022 *ADMM for Constrained iLQR*（ADMM-iLQR 框架来源）
> - 腾讯 Changxi You 2022 *Real-Time Motion Planning Using Constrained iLQR*（IV-B-3 碰撞多边形构造）

---

## 1. 功能描述

### 1.1 在 ADMM-iLQR 中的位置

`multi_candi_traj_optimizer`（MCTO）对 EUDM 给出的每条候选轨迹跑一次 ADMM-iLQR 求解。ADMM 把"最优性"和"可行性"拆成两个交替求解的子问题：

$$
\min_{x,u}\ f(x,u) + g(z)\quad \text{s.t.}\ x=z,
\qquad g=\text{可行集的示性函数}
$$

| 步骤 | 负责 | 实现 |
|---|---|---|
| x-update | 动力学 + 代价最优 | iLQR（`AdmmIlqrSolver`） |
| **z-update** | **把轨迹投影到可行集** | **`ConstraintProjection`（本文档）** |
| λ-update | 对偶上升 | `UpdateMultipliers` |

`ConstraintProjection` 是 z-update 算子。输入 iLQR 输出的 $\hat x$ 与对偶变量 $\lambda$，输出共识变量 `z_x`，覆盖三类约束：

1. **障碍物避让** + **道路边界** —— 合并在一次交集投影中完成（`ProjectXyHalfPlanes`），只改 $(x,y)$；
2. **航向与速度** —— 逐维钳制（`ProjectThetaAndVelocity`），只改 $(\theta,v)$；
3. 控制量上下界由 `ProjectControl` 单独处理。

### 1.2 设计目标

作为 ADMM 的投影算子，它必须同时满足三条，缺一不可：

| 目标 | 为什么必须 |
|---|---|
| **是真正的投影算子**（nonexpansive） | 否则 ADMM 无收敛性可言，甚至没有有意义的不动点 |
| **不动点即 KKT 点** | 残差归零必须等价于"轨迹可行"，否则"收敛"这个信号毫无意义 |
| **目标点动力学可达** | z 若提出 $x$ 追不上的要求，残差降不下去、λ 线性增长，必然跑满迭代 |

第 2 节的理论构造与第 4 节的实现都是围绕这三条展开的。

---

## 2. 理论基础

### 2.1 闵可夫斯基碰撞多边形

#### 2.1.1 它解决什么问题

避障的本质是判断"自车矩形与障碍物多边形是否相交"，这是**体对体**的碰撞检测。它每规划周期、每障碍物、每时间步都要算，代价高；而且投影时还需回答"把自车参考点挪到哪里才刚好不撞"。

闵可夫斯基和的作用是**一次性把体对体检测降维成"点对多边形"**：预处理阶段对每个障碍物构造一个固定的凸多边形 $\mathcal{C}$（碰撞多边形），之后只需判断**一个点**（自车参考点 $p$）是否落在 $\mathcal{C}$ 内——一次 $O(\text{边数})$ 的半平面测试，即 [collision_polygon.cc](../../modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.cc) 的 `Contains`。三角函数与多边形构造全部落在预处理，迭代内极省。

#### 2.1.2 定义与核心恒等式

对障碍物 j、时间步 i，定义（论文式 22-23）：

$$
\mathcal{C}_i = O_i \oplus (-E_i) = \{\, o + q \mid o \in O_i,\ q \in -E_i \,\}
$$

其中 $O_i$ 为障碍物凸多边形（bbox 角点或 OCC 凸包，位姿取预测 `prediction[i]`），$E_i$ 为自车矩形 footprint（相对状态参考点，含安全 margin），$-E_i$ 为其关于参考点的反射。碰撞多边形满足**核心恒等式**：

$$
p \in \mathcal{C}_i \iff \text{自车框(参考点位于 } p) \cap O_i \neq \varnothing
$$

> **恒等式为何成立**：两框相交 $\iff$ 存在公共点，即存在 $e\in E_i$（自车框相对参考点的形状，随 $p$ 平移到 $p+e$）与 $o\in O_i$ 使 $p+e=o$，即 $p=o-e=o+(-e)$。而 $\{o-e\}$ 遍历正是 $O_i\oplus(-E_i)=\mathcal{C}_i$。故"存在公共点" $\iff p\in\mathcal{C}_i$。

于是原本昂贵的体对体检测，变成"点 $p$ 是否在固定多边形 $\mathcal{C}_i$ 内"。下图 (a)–(d) 完整演示了这条链路（自车框 5×2、障碍物矩形、后轴参考点 ★）：

![闵可夫斯基碰撞多边形原理](images/minkowski_principle.png)

- **(a) 场景**：蓝色自车框 $E$ 画在参考点（原点 ★=后轴中心），橙色障碍物框 $O$。注意车厢几何中心在参考点前方 `center_offset`（后轴到中心）。
- **(b) 反射 $-E$**：自车框关于参考点做**点对称**（每角 $(w_x,w_y)\to(-w_x,-w_y)$，灰箭头）——反射的必要性见 §2.1.4。
- **(c) 求和 $\mathcal{C}=O\oplus(-E)$**：$O$ 中每点加上 $-E$ 中每点；对两凸多边形等价于"所有顶点两两相加再取凸包"。图中淡橙小框是 $O$ 平移到 $-E$ 各顶点的位置，其包络正是红色 $\mathcal{C}$（矩形⊕矩形=八边形）。
- **(d) 恒等式验证**：对 46×46 个候选参考点逐点采样，红点=在 $\mathcal{C}$ 内、灰点=在外，并**逐点 `assert`"在 $\mathcal{C}$ 内"完全等于"自车框放这儿真的和 $O$ 相交"**。`p_in`（★在红区内）自车框压上 $O$；`p_out`（★在外）两框分离。

#### 2.1.3 构造的直观理解：$-E$ 沿 $O$ 滑一圈扫出 $\mathcal{C}$

由 $\mathcal{C}=\bigcup_{o\in O}\big(o+(-E)\big)$：把 $-E$ 的参考点贴着 $O$ 的边界滑一圈，$-E$ 扫过区域的**外包络正好是碰撞多边形 $\mathcal{C}$ 的边界**。下面是障碍物为**凸五边形**时的扫掠动画（$-E$ 参考点=黑点沿 $O$ 边界移动，绿色为累积副本，红色为逐步扫出的 $\partial\mathcal{C}$，虚线为目标 $\mathcal{C}$）；五边形 5 边 + 自车框 4 边 = **9 边形**，说明方法对任意凸多边形（含 OCC 精确轮廓）通用，这正是椭圆包络做不到的：

![-E 沿五边形滑一圈扫出 C](images/minkowski_sweep.gif)

> 若查看器不支持 GIF 动画，见扫掠完成后的静态结果 [minkowski_sweep_result.png](images/minkowski_sweep_result.png)。代码里无需真去"滑"——`MinkowskiSumConvex` 直接用"顶点两两相加取凸包"（对凸多边形等价）一步算出。

#### 2.1.4 反射的必要性

严格的位形空间（C-space）障碍是 $O\oplus(-E)$。论文式 (23) 写作 $\{P'+P''-P\}$（即 $O\oplus E$）仅当自车框**关于参考点中心对称**时才与反射版等价。本模块状态参考点为**后轴中心**（见 §5.1），`rear_axle_to_center ≠ 0`，$E$ 非中心对称，**必须用反射版 $-E$**，否则 (d) 的恒等式会错位、碰撞多边形算错。图 (b) 中 $-E$（绿）相对 $E$（蓝虚线）是绕 ★ 翻转 180°，而非平移。对应 `BuildReflectedEgoFootprint`（末尾对角点取负）。

#### 2.1.5 半平面表示

$\mathcal{C}_i$ 为凸多边形，边数 = $|O_i| + 4$（矩形⊕矩形 = 八边形，五边形⊕矩形 = 九边形），半平面表示由 `Finalize` 预计算：

$$
\mathcal{C}_i = \{\, x \mid a_j^\top x \le b_j,\ j=1..m \,\},\quad a_j = \text{单位外法线},\ b_j = a_j^\top v_j
$$

`Contains(p)` 即 AABB 快筛 + 全部 $a_j^\top p \le b_j$。

### 2.2 碰撞约束的非凸性与半平面松弛

碰撞约束是 $x\notin\mathrm{int}(\mathcal{C})$。$\mathcal{C}$ 是凸的，但**它的补集非凸**——这是全部困难的唯一来源。由 §2.1.5 的半平面表示：

$$
\mathcal{C}=\bigcap_j\{x\mid a_j^\top x\le b_j\}
\quad\Longrightarrow\quad
x\notin\mathrm{int}(\mathcal{C})\ \iff\ \exists j:\ a_j^\top x\ge b_j
$$

**非凸性完全体现在这个"存在某个 $j$"（即半平面之并）上，而每个分支本身是一个凸的半平面。**

![碰撞约束的非凸性与半平面松弛](images/halfplane_constraint.png)

因此处理它的正路是：

> **由决策层选定一个分支——从左绕 / 从右绕 / 跟在后面——约束就退化成一条线性不等式 $n^\top x\ge b$；剩下的是纯凸问题，交给 ADMM 求到收敛。**

选分支即选**同伦类**，本来就是决策层的职责（`DetermineObstaclePassDirection` + `target_directions_`）。给定方向 $n$，取 $\mathcal{C}$ 沿 $n$ 的**支撑值**作为约束右端：

$$
b=\mathrm{SupportValue}(\mathcal{C},n)=\max_{v\in\mathcal{C}} n^\top v
$$

$n^\top x\ge b$ 表示自车参考点落在 $\mathcal{C}$ 沿 $n$ 的整条支撑线之外，是安全域的**凸子集**——满足它一定不碰撞，代价是贴角通过时略保守（见 §5.2）。

**关键性质**（图 b）。半平面投影是精确的欧氏投影：

$$
z = p + \max(0,\ b - n^\top p)\,n
\quad\Longrightarrow\quad
n^\top z = \max(b,\ n^\top p)\ \ge b\ \ \textbf{恒成立}
$$

$z$ 的法向分量被钉死在 $b$ 上，**与采样点 $p=\hat x+\lambda/\sigma$ 落在哪里无关**。这直接兑现了 §1.2 的前两条目标：

- 单条半平面投影 firmly nonexpansive，多条的复合仍 nonexpansive，**ADMM 收敛理论完整适用**；
- 不动点满足 $z^{*}=\hat x$ 且 $n^\top z^{*}\ge b$，故 $\hat x$ 必然可行 ——

$$
\textbf{不动点集}=\{\hat x\ \text{可行},\ \lambda\ \text{落在法锥内}\}=\textbf{KKT 点集}
$$

于是残差 $\to 0$ **就是**可行性证书；反过来 λ 持续增长就是"这个候选真的不可行"的有效信号。

### 2.3 安全余量语义

论文式 (26) 用 `d_min > 0` 对碰撞多边形外扩 standoff。本模块等价地把纵/横 margin **先膨胀进自车框** $E$ 再做 Minkowski（多边形各边外移 $d$ ≡ 自车框各向膨胀 $d$，差别仅角部尖/圆，膨胀法略保守且免圆弧处理）。速度相关侧向 margin、OCC 专用 margin 均映射为 $E$ 的膨胀量。

因此 **"$x$ 落在 $\mathcal{C}$ 内"不等于真实碰撞**，而是"侵入了安全余量"。这一区分决定了 §4.5 的失败判据取值。

### 2.4 动力学可达性

约束在几何上正确还不够，还必须**动力学上可达**。自车不能横向瞬移：从第 0 步的初始状态出发，第 $i$ 步相对参考轨迹的横向偏移上限约为

$$
\Delta l_{\max}(i)=\tfrac12\,a\,t_i^2,\qquad t_i=i\cdot dt
$$

若约束右端照搬支撑值 $b_{full}$，在冲突发生于近端（自车已经贴着障碍物或已经压线）时，前几步会提出 $x$ 永远追不上的目标：残差降不下去、λ 线性增长、ADMM 必然跑满迭代——**而这与投影格式是否正确无关**。所以实际使用的右端取

$$
b = \min\big(b_{full},\ n^\top X_{ref}[i] + \tfrac12 a t_i^2\big)
$$

约束沿可达包络平滑爬升，到位后不再是限制（§4.3.5）。

---

## 3. 接口说明

### 3.1 输入

| 输入 | 来源 | 说明 |
|---|---|---|
| `X_ref`（`std::vector<State>`） | `AdmmIlqrSolver::Solve()` 的 `reference` | EUDM 候选轨迹重采样结果。提供每步航向（构建自车框）、切/法向、以及约束的线性化点 |
| `X_traj`（`std::vector<State>`） | ADMM 的 $\hat x$（过松弛后的 iLQR 输出） | 待投影的状态轨迹 |
| `admm_data->lambda_x` / `sigma` | `AdmmIlqrSolver` | 构成采样点 $p=\hat x+\lambda/\sigma$ |
| `obstacle_ellipses_` | `GenerateObstacleEllipsePlatoon` | 过滤后的障碍物：指针、逐步预测、尺寸、逐步碰撞多边形 |
| `frame` / `reference_line_info` | `Frame` | 路沿查询（`GetLateralBounds`）与参考线投影 |

### 3.2 输出

| 输出 | 说明 |
|---|---|
| `admm_data->z_x[i](0..1)` | 投影后的 xy（障碍物与路沿的交集） |
| `admm_data->z_x[i](2..3)` | 投影后的 θ / v（`ProjectThetaAndVelocity`） |
| `infeasible_steps()` / `worst_infeasibility()` | 上一次 z-update 中半平面交集为空的步数与最大残余违反量 |
| `MaxPenetration(X)` | 给定轨迹相对按 `X_ref` 航向缓存的碰撞多边形的最大穿透深度，供 ADMM 迭代诊断使用 |
| `MaxOutputPenetration(X)` | 按输出轨迹的航向和速度重建自车轮廓后计算穿透，供候选出口验收 |
| `MaxRoadViolation(X)` | 按输出轨迹的牵引车四角位置重新查询道路边界，供候选出口验收 |

### 3.3 配置

`ConstraintConfig`（`planning_task_config.proto`）：

| 参数 | proto 默认 | conf 取值 | 含义 |
|---|---|---|---|
| `lon_safety_margin` | — | 5.0 | 纵向安全 margin（膨胀进自车框半长） |
| `lat_safety_margin` | — | 1.0 | 横向安全 margin 基值（速度相关，见下） |
| `use_polygon_projection` | `false` | `true` | 走碰撞多边形 + 半平面路径。`false` 保留早期的内接椭圆支撑函数路径作为退路 |

`AdmmIlqrSovlerConfig` 中与本模块相关的：`sigma`(10.0)、`tol_admm`(0.1)、`max_admm_iter`(20)、`enable_adjust_sigma`(false，见 §5.3)。

代码内常量：

| 常量 | 值 | 位置 | 含义 |
|---|---|---|---|
| `kConflictRange` | 3.0 m | `AppendObstacleHalfPlanes` | 冲突窗口，兼作 $x$ 相对 $X_{ref}$ 的活动余量 |
| `kLatAccelLimit` / `kLonDecelLimit` | 2.0 m/s² | 匿名 namespace | 可达性上限加速度，与 `ProjectThetaAndVelocity` 的 `kAyLimit` 同口径 |
| `kMaxSweeps` / `kFeasTol` | 8 / 1e-3 | `ProjectXyHalfPlanes` | 循环投影轮数、交集为空判据 |
| `kPenTol` / `kPenProgressTol` / `kPenStallIters` | 1e-3 / 0.002 / 3 | `Solve` | 穿透收敛门 |
| `kLonSafetyMarginOcc` / `kLatSafetyMarginOcc` | 1.0 / 0.2 | `BuildCollisionPolygons` | OCC 障碍物专用 margin |
| `kRoadBoundsLimitBuffer` | 0.2 m | `GetLateralBounds` | 路沿额外留白 |

侧向 margin 随速度分段（`SpeedDependentLatMargin`）：30 km/h 以下取基值，60 km/h 以上取基值 + 0.4，中间线性插值，两个断点处连续。

---

## 4. 实现方案

### 4.1 时序

```
每规划周期、每条候选轨迹：
  AdmmIlqrSolver::Solve()
    ├─ X_ref_ = reference
    ├─ GenerateObstacleEllipsePlatoon(frame, ref_line_info)      障碍物过滤 + 逐步预测
    ├─ BuildStepConstraints(frame, ref_line_info, X_ref_)   ★ 每候选一次
    │    ├─ BuildCollisionPolygons(X_ref_)                       §2.1 的 Minkowski 多边形
    │    ├─ for 每个障碍物:
    │    │     DetermineObstaclePassDirection(...)               绕行方向，定死不再改
    │    │     AppendObstacleHalfPlanes(obs, X_ref_, direction)
    │    └─ AppendRoadHalfPlanes(frame, ref_line_info, X_ref_)
    └─ ADMM 迭代 × max_admm_iter
         ├─ iLQR (x-update)
         ├─ ProjectControl  → z_u
         ├─ ProjectState    → ProjectXyHalfPlanes  +  ProjectThetaAndVelocity
         ├─ UpdateMultipliers (λ-update)
         └─ 收敛判据：均值残差 + 穿透（§4.5）
```

**所有昂贵计算都在 `BuildStepConstraints` 一次完成**：三角函数、Minkowski 归并、`XYToSL` / `GetRoadWidth` / `SLToXY`、绕行方向决策。ADMM 迭代内只剩点积。

**决策与线性化点必须在建图阶段定死。** 若绕行方向或线性化点在迭代中变动，凸子问题每轮都不一样，会产生极限环。要更新只能放到外层 SCP（§5.3）。

### 4.2 几何基础库 `collision_polygon.{h,cc}`

```cpp
struct ConvexCollisionPoly {
  std::vector<PolyPoint> vertices;  // CCW
  std::vector<PolyPoint> normals;   // a_j 单位外法线（预计算）
  std::vector<double>    offsets;   // b_j = a_j · v_j
  double min_x, max_x, min_y, max_y;  // AABB 快筛
  bool valid;                       // 退化（<3 顶点或零面积）时 false

  void Finalize();
  bool Contains(const PolyPoint& p, double eps = 1e-9) const;
  double RayExitDistance(const PolyPoint& p, const PolyPoint& n) const;
};

// 安全半平面，约束为 n·x >= b
struct HalfPlane { PolyPoint n; double b = 0.0; };

// C 沿 n 的支撑值 max_{v in C} n·v —— 多边形转半平面约束的唯一入口
double SupportValue(const ConvexCollisionPoly&, const PolyPoint& n);

// p 到 C 的有符号距离：内部为负（= 穿透深度的相反数），外部为正
double SignedDistance(const ConvexCollisionPoly&, const PolyPoint& p);

// 把 p 投到若干半平面的交集上（循环投影），返回残余违反量
double ProjectOntoHalfPlanes(const std::vector<HalfPlane>&, int max_sweeps,
                             PolyPoint* p);

std::vector<PolyPoint> BuildReflectedEgoFootprint(double theta, double half_len,
                                                  double half_wid,
                                                  double center_offset);
std::vector<PolyPoint> BuildBoxCorners(double cx, double cy, double theta,
                                       double half_len, double half_wid);
ConvexCollisionPoly MinkowskiSumConvex(const std::vector<PolyPoint>& a,
                                       const std::vector<PolyPoint>& b);
```

实现要点：

1. **Minkowski 归并**：两 CCW 凸多边形各从最低点（y 最小，平局取 x 最小）起，边向量按极角双指针归并，$O(m+n)$；极角差 < 1e-9 视为共线合并。
2. **反射**：`BuildReflectedEgoFootprint` 返回 $-(R(\theta)\cdot corner + o)$，$o=center\_offset\cdot(\cos\theta,\sin\theta)$。
3. **零面积拒绝**：`Finalize` 算多边形面积，`|area| < 1e-9` 时 `valid=false`，下游跳过（安全侧）。
4. **`SignedDistance` 取各边中的最大值** $\max_j(a_j^\top p-b_j)$：内部时等于最近边距离的相反数（精确的穿透深度），外部时是真实距离的下界（最近特征为顶点时偏小），用作冲突窗口判据偏保守、方向正确。

### 4.3 `BuildStepConstraints()`

产出 `std::vector<std::vector<HalfPlane>> step_half_planes_`（长度 `horizon+1`），**每步典型 2~4 条**：路沿固定两条，落在冲突窗口内的障碍物各一条。

![BuildStepConstraints 产出的半平面](images/build_step_constraints.png)

所有半平面都从 $i=1$ 起挂：$i=0$ 是固定初始状态（`z_x[0]` 恒等于 `X_[0]`，否则 `lambda_x[0]` 会发散累积），约束施加在那里没有意义。

#### 4.3.1 绕行方向决策

`DetermineObstaclePassDirection` 由障碍物中心相对 $X_{ref}$ 最近点的叉乘定初值（障碍物在左 → 右绕，反之左绕），再校验两侧可行性：

$$
l^{need}_{left}=\text{end}\_l+\tfrac{w}{2}+c\le \max_l,
\qquad
l^{need}_{right}=\text{start}\_l-\tfrac{w}{2}-c\ge \min_l
$$

首选方向不可行则翻到另一侧；两侧都不可行时写入 `direction = 0`，触发纵向兜底（§4.3.3）。

**判据只问"车身过不过得去"。** $c$ 取固定硬间距 0.2 m（与 `GetLateralBounds` 扣的 buffer 同口径），**不是**速度相关的舒适 margin $m_{lat}$。$m_{lat}$ 只用来撑碰撞多边形、决定半平面的位置，参与"能不能过"的判定会让舒适上差几厘米就翻到另一侧——换回来的只是横向间距，代价却是一次横穿车道的机动。实测相邻车道卡车贴线行驶时，用 $m_{lat}$ 判据会因 0.18 m 的舒适缺口把 96% 的帧判成左绕，而车身实际还有 0.60 m 净距。

**$[\min_l,\max_l]$ 由 `GetMotionBounds` 给出，含两层限制：**

1. **车身留在路内**（`GetLateralBounds`）：$\max_l=\text{road}_{left}-\tfrac{w}{2}-c$，右侧同理。
2. **决策层没让变道时，参考点留在车道线以内**：$\max_l\leftarrow\min(\max_l,\ \text{lane}_{left})$。

第 2 条只在 EUDM 选 `LANE_KEEPING` / `PLATOON_FOLLOWING` 时生效；选 `LANE_CHANGE_*` / `NUDGE` 或没跑 EUDM（如收费站）时不加。

限制的是**参考点**而不是车身：车身可以压线、部分探进隔壁车道去避让（这本就是车道内的横向机动），但参考点越线意味着整车挪过去了，那属于变道、是决策层的事。约束层自行产出跨车道机动，等于解到 EUDM 选定同伦类之外的问题——决策层按"跟队列"评估代价选中该候选，优化层却横穿两条车道，两层互相打架，还会因目标不可达把 ADMM 顶到跑满迭代。

三个实现要点：

- **车道线上限是同伦偏好，障碍物间距是安全约束：本步两者冲突时让前者退回路沿。** 判据侧（`DetermineObstaclePassDirection`）仍按车道线判，只有半平面侧让位——绕行方向该不该跨车道是决策问题，而"这一步能不能解出来"是可行性问题，不能因为前者把后者变成空集。实测旁车道斜停目标把自车往内侧推时，不让位会让半平面交集为空、ADMM 跑满迭代、穿透超过 `lat_safety_margin` 导致候选被整条拒掉，进而全部候选失败、退化成急停。
- **限制的是"相对参考线的横向偏移 ≤ 半个车道宽"，不是"到车道线的绝对距离"。** 后者要减去参考线与车道中心线的偏移，而编队虚拟参考线的这个偏移本身会漂，上限跟着抖到 0.6 m。参考线本就贴着自车车道跑，两种口径等价，前者不依赖那个会漂的量。取不到车道中心线参考线时直接不加限制——虚拟线自己的"车道宽"是按目标车轨迹拟合的，不是真车道线。
- **收窄后仍要包含自车当前横向位置**（`ego_l_`）。贴着车道线走时若把"已经在这儿"判成不可行，绕行方向会在压线避让与纵向跟停之间来回抖，表现为幽灵刹车。

> **绕行方向判据与路沿半平面必须共用 `GetMotionBounds`**：前者判"能不能从这侧过去"、后者决定实际能推到哪，口径不一致会得出一个自己都实现不了的绕行方向。实测只在判据侧加限制、半平面仍按舒适 margin 推，自车参考点会被推到越线 0.7 m，等于偷偷完成了一次变道。

#### 4.3.2 障碍物半平面与冲突窗口

$$
n=\begin{cases}
+n_{road} & \text{direction}=+1\ (\text{左绕})\\
-n_{road} & \text{direction}=-1\ (\text{右绕})\\
-t_{road} & \text{direction}=0\ (\text{跟在后面})
\end{cases}
\qquad
b=\mathrm{SupportValue}(\mathcal{C}_i,n)
$$

**冲突窗口是必需的**：横向半平面本身不含任何纵向信息，若无条件施加，同一时刻在相邻车道 50 m 外的车也会把自车挤出车道。纵向关系全靠这个窗口表达：

```cpp
if (SignedDistance(poly, X_ref[i].head<2>()) > kConflictRange) continue;  // 3.0 m
```

`SignedDistance` 是二维的，所以放大窗口不会误伤纵向远处的车。窗口取 3.0 m 而不是"仅 $X_{ref}$ 穿透时才挂"，是因为**窗口按 $X_{ref}$ 划，必须给 $x$ 留出相对 $X_{ref}$ 的活动余量**：只按穿透挂约束时，$X_{ref}$ 擦身而过的障碍物一条约束都没有，$x$ 被别的约束推过来时会直接扎进去。窗口内未违反的半平面是 `max(0,·)`，不产生任何推力，所以放宽窗口是纯收益。

#### 4.3.3 两侧夹死时的纵向兜底

`direction == 0` 时改挂 $n=-t_{road}$ 的纵向半平面：

$$
-t_{road}^\top x \ge \max_{v\in\mathcal{C}_i}\big(-t_{road}^\top v\big)
\quad\Longleftrightarrow\quad
\text{自车车头落在障碍物（含 margin）尾部之后}
$$

z-update 把 $x$ 往后推，iLQR 只能靠减速实现——**这是投影唯一的纵向手段，且不需要任何特殊代码**。前置条件：障碍物必须在自车前方（$t_{road}\cdot(\text{obs}-X_{ref}[i])>0$），否则这条约束会要求自车倒退。

#### 4.3.4 路沿半平面

在 $X_{ref}[i]$ 的参考线投影点 $o$ 处把路沿线性化成两条（$n$ 为该点参考线左法向，$[\min_l,\max_l]$ 来自 `ComputeLateralBounds`）：

$$
n^\top x \ge n^\top o + \min_l
\qquad\text{与}\qquad
-n^\top x \ge -(n^\top o + \max_l)
$$

边界不再只扣半车宽。实现先按 `X_ref[i]` 的车身航向构造牵引车四个角点，每个角点在自身所在的 $s$ 查询道路左右宽度，再将该角点对参考点法向平移量的限制线性化为一个区间；四个区间求交后得到 $[\min_l,\max_l]$。因此斜行时的车长横向投影、后轴偏置以及车头车尾遇到不同路宽都会进入道路半平面。

位移量级 ~1 m、道路曲率半径远大于此，固定航向的线性化误差通常较小。这样做换来的是**路沿与障碍物在同一个交集里求解**，而不是"先推出障碍物、再把结果钳回路沿内"两次串行覆盖——后者会让两个约束互相抵消，且无法分辨"钳制"与"真的无解"。

道路边界不能按未来种子的 `ref_l ± 0.2` 扩张，也不经过基于种子的 `ReachableHalfPlane` 裁剪。`max_l < min_l` 时保留空集，不能塌到一个不满足原始道路边界的中点。

起点已有的越界量单独处理：以求解器固定起点 `x0` 查询道路上下界，记录左右两侧的初始违反量。每一步仅允许保留该初始量的 `1 - 3r² + 2r³` 倍，其中 `r = clamp(t / 3s, 0, 1)`；3 秒后余量归零。起点在路内时恢复余量始终为零，未来种子越界不能增加它。

控制限幅并重新前推后，`MaxRoadViolation` 按输出位置和输出航向重新构造牵引车四角，并在各角点所在 $s$ 查询道路宽度，使用同一份初始恢复预算检查道路约束。超过 1 mm 数值容差、道路区间为空或无法获得有效边界时拒绝候选。当前仍未加入挂车独立姿态，见 §5.3。

#### 4.3.5 可达性上限 `ReachableHalfPlane()`

§2.4 的实现，目前仅用于障碍物半平面：

```cpp
HalfPlane ReachableHalfPlane(const Position& n, double b_full,
                             const Position& p_ref, int i,
                             double accel_limit) const {
  const double t = i * dt_;
  return {n, std::min(b_full, n.dot(p_ref) + 0.5 * accel_limit * t * t)};
}
```

![可达性上限](images/reachability_cap.png)

对典型的 0.475 m 贴身绕行量，约束在 0.69 s（约 3.4 m）内爬到位；之后 $b_{full}$ 恒小于可达上限，这条限制自动失效。道路起点越界使用 §4.3.4 的独立恢复预算，不能依据未来种子放宽道路边界。

### 4.4 `ProjectXyHalfPlanes()`

```cpp
for (int i = 1; i <= horizon_; ++i) {
  if (step_half_planes_[i].empty()) continue;
  Position p = admm_data->z_x[i].head<2>();          // 已经是 X_hat + λ/σ
  const double residual =
      ProjectOntoHalfPlanes(step_half_planes_[i], kMaxSweeps, &p);
  admm_data->z_x[i](0) = p(0);
  admm_data->z_x[i](1) = p(1);
  if (residual > kFeasTol) {
    ++infeasible_steps_;
    worst_infeasibility_ = std::max(worst_infeasibility_, residual);
  }
}
```

`ProjectOntoHalfPlanes` 是**循环投影（POCS）**：逐条做 $p \mathrel{+}= \max(0,\ b-n^\top p)\,n$，扫最多 `kMaxSweeps` 轮，单轮内最大违反量 < 1e-4 提前退出，最后重新核对一遍得到残余违反量。

![循环投影](images/project_xy_halfplanes.png)

- 单条投影是精确欧氏投影、firmly nonexpansive；复合仍 nonexpansive，且**不动点集恰为交集**，§2.2 的收敛性论证对多约束情形同样成立。代价是落在交集内某点而非最近点（要最近点需 Dykstra），这对 ADMM 的正确性不影响。
- 典型 2~4 条半平面、角度分散，8 轮绰绰有余。
- **交集为空时如实上报**（图 b）：迭代在两条对立的线之间来回弹，残余违反量收不下去，计入 `infeasible_steps_`。这类"横向确实塞不下"的情形应当由纵向决策处理，投影层不做任何折中。

### 4.5 收敛与可行性判据

均值残差达标只说明**迭代停住了**，不说明避开了障碍物——碰撞约束通常只作用在十几步上，被整条 horizon 一平均就淹没了。因此在均值残差之外，直接查 $X$ 的穿透：

```cpp
const double pen = constraints_.MaxPenetration(X_);
pen_stall = (prev_pen - pen) < kPenProgressTol ? pen_stall + 1 : 0;
const bool pen_ok = pen <= kPenTol || pen_stall >= kPenStallIters;
if (primal_res < tol_admm && pen_ok) break;
```

- **停滞判据要求"连续多轮"无进展**：λ 需要若干轮才建立起来，头一两轮推不动是正常的，一轮就判停滞会过早退出。
- 穿透降不下去时也要停：自车此刻已经贴在余量里、或横向确实无解，再迭代只是空转。
- **出口失败判据**：控制限幅并重新前推后，`MaxOutputPenetration` 按输出状态的航向和速度重新构造每一步碰撞多边形。纯车身穿透超过 0.02 m 时 `Solve()` 返回 false，该候选被 `SolveCandidates` 丢弃；完整多边形穿透仍用于输出舒适间距诊断。
- `MaxPenetration` / `MaxOutputPenetration` 均从 $i=1$ 起算，与约束的施加范围一致。前者保留固定 `X_ref` 几何以控制 ADMM 迭代开销，后者只在出口执行，避免优化后航向变化造成漏检。

---

## 5. 补充说明

### 5.1 坐标与参考点

- bicycle model 为后轴运动学模型（`bicycle_model.h`），状态 $(x,y)$ 为**后轴中心**。
- 自车 footprint 的几何中心在参考点前方 `truck_config.tractor_config().rear_axle_to_center()`，作为 `center_offset` 传入 `BuildReflectedEgoFootprint`。
- 因此 $E$ 非中心对称，Minkowski 必须用反射版 $-E$（§2.1.4）。

### 5.2 关键设计取舍

| 取舍 | 选择 | 理由 |
|---|---|---|
| 单条半平面 vs 完整多边形约束 | 单条 | 一条半平面是安全域的凸子集，满足即不碰撞；换来"决策一次、其后全凸"。代价是贴角通过略保守，必要时可在冲突窗口内按角点补第二条 |
| 支撑值 vs 最近边 | 支撑值（沿决策方向） | 最近边会在多边形 medial axis 两侧跳变，相邻时间步可能一个往侧推一个往后推，破坏同伦一致性 |
| POCS vs Dykstra | POCS | 只需 nonexpansive + 不动点集为交集，ADMM 不要求投到最近点；POCS 更省 |
| 迭代中重新线性化 vs 固定 | 固定 | 迭代中变动会让凸子问题每轮不同、产生极限环；重新线性化只能放到外层 SCP |
| 交集为空时折中 vs 上报 | 上报 | 取"中间值"会得出谁都不满足的解，且掩盖了本该由纵向处理的无解情形 |

### 5.3 已知限制与演进方向

1. **代价尺度失衡（首要）**。转向代价 `steer 500 × v²×2`（`ScheduleWeights` 中随速度平方放大，5 m/s 时已达 2.5e4）远大于 ADMM 位置罚 `sigma=10`，浅冲突下 iLQR 宁可承受穿透也不肯转向，导致 $X$ 跟不上 $z$。单纯提高 `sigma` 不是解——σ 一大 $x$ 就跑出 $X_{ref}$ 处线性化的有效范围。`enable_adjust_sigma`（自适应罚参数，上限 200）已接通但**默认关闭**，前提条件见下条。
2. **外层 SCP**。ADMM 收敛后围绕新的 $X$ 重建一次约束再解，可同时解决"线性化失效"与"罚参数提不上去"，是抬高 `kSigmaMax` 的前提。代价是耗时翻倍。
3. **挂车**：`is_trailer_jointed()` 时应增加挂车第二个 box（航向首版可近似取自车航向），每障碍物两组碰撞多边形，半平面取更严者。
4. **非凸 OCC 凸分解**：Hertel-Mehlhorn 分解后逐块 Minkowski，支撑值取各块最大。
5. **远端截断**：障碍物预测在 `0.7 × horizon` 之后被冻结，后车追赶场景的末段欠约束。
6. **早期椭圆路径**：`use_polygon_projection=false` 时走的 `ProjectObstacles` + `ProjectRoadBound` 保留为退路，不具备本文档描述的收敛性质。`RayExitDistance` 目前仅被单测使用。
7. **整车跨车道的入口只在 EUDM**（§4.3.1）。压线避让不需要决策层授权，但参考点越线（整车挪过去）需要。当前 DCP 树只产出 `LANE_KEEPING` / `LANE_CHANGE_*` / `PLATOON_FOLLOWING`，从不产出 `NUDGE`；本车道连压线都过不去时 MCTO 会走纵向兜底减速跟停，不会自行借道。这是设计意图——借道属于决策，应由 EUDM 出 `NUDGE` 或变道来表达。
8. **`GetRoadWidth` 偶发返回窄值**（实测 4.15 m 总路宽，正常 11.25 m），会让路沿上限塌到 0.6 m、误判"两侧夹死"并触发纵向跟停。属参考线宽度查表的既有问题，本文档范围外，但会直接污染路沿半平面。

---

## 6. 验证

### 6.1 几何正确性

用**独立 SAT box-overlap oracle**（不复用 `Box2d`，真正交叉验证）对几何库校验：核心恒等式 `p ∈ 碰撞多边形 ⟺ 两 box 相交` 采样 **432,700 点、0 处不一致**；margin 膨胀、center_offset 平移、退化用例（共线合并 / 极小障碍 / 零面积拒绝）全部通过。单测见 `collision_polygon_test.cc`。

### 6.2 场景验证

| 场景 | 关注点 |
|---|---|
| `two_static`（三车道环道，左右各一静止障碍物、前后错开 25 m） | 绕行方向正确性、逐步半平面生效、交集为空上报、纵向兜底 |
| `oval_3lane` + 领航车（无障碍物） | 无冲突时零副作用，耗时基线 |
| 旁车道贴线卡车（自车+领航车 15 m/s 在最右车道，中间车道卡车 12 m/s 贴右侧车道线） | 绕行方向不跨车道、与 EUDM 决策同伦 |
| 本车道半幅受阻（编队跑起来后，在自车与领航车之间放一个压住本车道右半幅的静止障碍物） | 压线避让：车身可越线、参考点不越线 |
| 收费站 OCC（`PLATOON_TOLL_GATE`） | 窄通道通过性、OCC 凸包路径 |
| 旁车道会车 / 借道绕障 | 侧向让量、无 zigzag |

关注指标：`z_x` 相对碰撞多边形的穿透步数与深度（衡量投影本身是否正确）、`X_out` 的穿透（衡量 iLQR 是否吃下约束）、ADMM 迭代数、`infeasible_steps`、单帧耗时。

### 6.3 基线数据

`two_static` 场景（`sim.sh -S two_static -p -c -platoon`）：

| 指标 | 值 |
|---|---|
| `z_x` 穿透步 / 平均深度（障碍物2） | 2.1 步 / 0.042 m（$X_{ref}$ 为 21.2 步 / 0.452 m） |
| `X_out` 最深穿透（障碍物2） | 0.409 m（$X_{ref}$ 为 1.301 m） |
| ADMM 收敛 / 跑满迭代 | 810 / 37，平均 1.29 次 |
| MCTO 单帧耗时 | 2.05 ms（max 9.73 ms） |
| 纵向兜底触发 | 10 次 |
| 交集为空 | 102 帧（每帧 1~4 步） |

`oval_3lane` 无障碍物回归：跑满迭代 0、收敛 1041、平均 1.01 次、MCTO 1.60 ms（max 3.66 ms），前向/后向 pass 失败 0、紧急停车 0、候选全失败 0。

旁车道贴线卡车场景（120 s，EUDM 全程 `PLATOON_FOLLOWING`），§4.3.1 两条判据的对拍：

| 指标 | 舒适 margin + 路宽（旧） | 硬间距 + 车道宽（现） |
|---|---|---|
| 绕行方向 | 左绕 1830 / 右绕 66 | **右绕 1074 / 左绕 0** |
| 自车相对车道中心线 $l$（p50 / p95） | +0.27 / +1.17 m | **+0.02 / +0.85 m** |
| 越出本车道的帧 | 3.3% | **0.2%** |
| ADMM 跑满迭代 | 487 / 631 帧 | **17 / 990 帧** |
| MCTO 单帧耗时 | 5.65 ms（max 10.72） | **2.94 ms（max 6.94）** |
| 最深穿透 | — | 0.209 m |

跑满迭代率从 77% 降到 1.7%，是因为旧判据要求自车 6 s 内横穿两条车道，$z$ 提出的目标 $x$ 追不上，残差降不下去（同 §2.4 的可达性问题）。

压线避让（障碍物占 $l\in[-2.4,-0.4]$，本车道左半幅只剩 1.475 m 通道）：

| 量 | 值 |
|---|---|
| 绕行方向 | 左绕（`need_l_left`=1.075 ≤ $\max_l$=1.875） |
| 自车参考点横向峰值 | **1.177 m**（车道线 1.875，未越线）；平滑升起、平滑回落，无振荡 |
| 车身左缘 | 2.452 m → 压线、探进邻道 0.58 m |
| 与障碍物实际净距 | 0.30 m |
| MCTO 单帧耗时 | 2.85 ms（max 5.45） |

注：该场景残留 12/57 次误判"两侧夹死"，来自 `GetRoadWidth` 偶发返回 4.15 m 总路宽（$\max_l$ 塌到 0.6）。这是参考线宽度查表的既有问题，与本节判据无关——车道上限侧实测从未小于 1.5 m。

`two_static` 对拍无回归：耗时 2.05 → 2.10 ms、跑满迭代同为 107、穿透告警同为 249、最深穿透 0.675 → 0.657 m；差异只有旧判据的 21 次误判"两侧夹死"被消除。
