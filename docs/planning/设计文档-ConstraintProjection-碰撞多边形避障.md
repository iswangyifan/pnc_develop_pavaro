# 设计文档 — ConstraintProjection 障碍物约束投影：椭圆支撑函数 → 闵可夫斯基碰撞多边形

> 模块路径：`modules/planning/tasks/optimizers/multi_candi_traj_optimizer/`
> 涉及文件（模块 `multi_candi_traj_optimizer/` 已按职责分子目录）：`constraint/constraint_projection.{h,cc}`、`constraint/collision_polygon.{h,cc}`（新增）、`types.h`（根，共享类型）
> 参考论文：
> - 港科大 2022 *ADMM for Constrained iLQR*（现有 ADMM 框架来源）
> - 腾讯 Changxi You 2022 *Real-Time Motion Planning Using Constrained iLQR*（IV-B-3 碰撞多边形，本次改造来源）

---

## 1. 功能描述

`ConstraintProjection` 是 `multi_candi_traj_optimizer` 中 ADMM-iLQR 求解器（`AdmmIlqrSolver`）的约束投影算子（ADMM 第二步 z-update）。每个 ADMM 迭代内，它把 iLQR 输出的原始状态轨迹 `X_hat` 投影到可行集，产出共识变量 `z_x`，包含三部分：障碍物避让（`ProjectObstacles`）、道路边界（`ProjectRoadBound`）、航向/速度约束（`ProjectThetaAndVelocity`）。

本次改造只针对 **障碍物避让** 部分（`ProjectObstacles`），流程为：

- **现状**：障碍物近似为内接椭圆（`a=0.5·length, b=0.5·width`），沿参考线切/法两条轴做支撑函数门控，命中后沿参考线法向 `n_curr` 平移 `t = center_proj ± (lat_support + truck_w_half)`。
- **改造后**：预处理阶段构建"自车矩形 ⊕ 障碍物凸多边形"的**闵可夫斯基碰撞多边形**（每障碍物、每时间步一个凸多边形）；投影阶段判断自车质心是否落入碰撞多边形，若落入则沿既定绕行方向（`target_directions_`）对多边形边界做**射线求交**，得到出射点作为投影目标。

### 1.1 现状问题（改造动机）

1. **内接椭圆系统性低估斜向间隙**：矩形沿方向 d 的支撑函数是 L1 范数 `a|d₁|+b|d₂|`，内接椭圆是 L2 范数 `√(a²d₁²+b²d₂²)`，L2 ≤ L1，斜 45° 最多低估 √2 倍 → 斜置障碍物要求的避让量偏小，靠 margin 兜底；若改外接椭圆则横向多让 40%，构成"椭圆两难"。
2. **双轴门控对斜置障碍物过触发**：矩形-矩形分离轴定理需要 4 条分离轴，只查切/法两条会误判"两轴重叠但对角轴分离"的擦肩。
3. **OCC 不规则多边形无法用椭圆合理包络**：收费站 OCC 静态障碍尤为突出。
4. **两个现存 bug**（详见 §5.3）：OCC margin 泄漏、速度相关侧向 margin 在 60 km/h 处跳变。

### 1.2 为什么适配 ADMM 框架（与腾讯论文的关系）

腾讯论文用的是 barrier-CILQR：约束进代价函数，用最近顶点锥分解（式 25）算有符号距离，barrier 梯度隐式决定绕行方向。本模块是 ADMM 分裂，z-update 是**投影算子**（indicator function 的投影），允许非光滑，但必须**显式**给出投影目标点。因此：

- 论文式 (22)(23) 的碰撞多边形构造**直接复用**；
- 论文的"最近边/最近顶点距离"**不复用**，改为"沿 `target_directions_` 方向射线求交"（理由见 §5.1），以保证 z 目标连续、绕行方向跨时间步一致、与现有极值合并框架兼容。

---

## 2. 理论基础

### 2.1 闵可夫斯基碰撞多边形

#### 2.1.1 它解决什么问题

避障的本质是判断"自车矩形与障碍物多边形是否相交"，这是**体对体（面对面）**的碰撞检测。它每规划周期、每障碍物、每时间步、每次 ADMM 迭代都要算，代价高；而且投影时还需回答"把自车参考点挪到哪里才刚好不撞"。

闵可夫斯基和的作用是**一次性把体对体检测降维成"点对多边形"**：预处理阶段对每个障碍物构造一个固定的凸多边形 $\mathcal{C}$（碰撞多边形），之后只需判断**一个点**（自车参考点 $p$）是否落在 $\mathcal{C}$ 内——一次 $O(\text{边数})$ 的半平面测试，即 [collision_polygon.cc](../../modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.cc) 的 `Contains`。三角函数与多边形构造全部落在预处理，迭代内极省。

#### 2.1.2 定义与核心恒等式

对障碍物 j、时间步 i，定义（腾讯论文式 22-23）：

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

由 $\mathcal{C}=\bigcup_{o\in O}\big(o+(-E)\big)$：把 $-E$ 的参考点贴着 $O$ 的边界滑一圈，$-E$ 扫过区域的**外包络正好是碰撞多边形 $\mathcal{C}$ 的边界**。下面是障碍物为**凸五边形**时的扫掠动画（$-E$ 参考点=黑点沿 $O$ 边界移动，绿色为累积副本，红色为逐步扫出的 $\partial\mathcal{C}$，虚线为目标 $\mathcal{C}$）；五边形 5 边 + 自车框 4 边 = **9 边形**，说明方法对任意凸多边形（含 OCC 精确轮廓）通用，这正是椭圆做不到的：

![-E 沿五边形滑一圈扫出 C](images/minkowski_sweep.gif)

> 若查看器不支持 GIF 动画，见扫掠完成后的静态结果 [minkowski_sweep_result.png](images/minkowski_sweep_result.png)。代码里无需真去"滑"——`MinkowskiSumConvex` 直接用"顶点两两相加取凸包"（对凸多边形等价）一步算出。

#### 2.1.4 反射的必要性

严格的位形空间（C-space）障碍是 $O\oplus(-E)$。论文式 (23) 写作 $\{P'+P''-P\}$（即 $O\oplus E$）仅当自车框**关于参考点中心对称**时才与反射版等价。本模块状态参考点为**后轴中心**（见 §5.2），`center_offset ≠ 0`，$E$ 非中心对称，**必须用反射版 $-E$**，否则 (d) 的恒等式会错位、碰撞多边形算错。图 (b) 中 $-E$（绿）相对 $E$（蓝虚线）是绕 ★ 翻转 180°，而非平移。对应 [collision_polygon.cc](../../modules/planning/tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.cc) 的 `BuildReflectedEgoFootprint`（末尾对角点取负）。

#### 2.1.5 半平面表示

$\mathcal{C}_i$ 为凸多边形，边数 = $|O_i| + 4$（矩形⊕矩形 = 八边形，五边形⊕矩形 = 九边形），半平面表示（`Finalize` 预计算）：

$$
\mathcal{C}_i = \{\, x \mid a_j^\top x \le b_j,\ j=1..m \,\},\quad a_j = \text{单位外法线},\ b_j = a_j^\top v_j
$$

`Contains(p)` 即 AABB 快筛 + 全部 $a_j^\top p \le b_j$。

### 2.2 射线求交（出射距离）

内部点 $p$ 沿单位方向 $n$ 到凸多边形边界的出射距离：

$$
t_{\text{exit}}(p, n) = \min_{\{\,j\,:\,a_j^\top n > \varepsilon\,\}} \frac{b_j - a_j^\top p}{a_j^\top n}
$$

- $O(m)$ 复杂度；出射点 $p + t_{\text{exit}}\cdot n$ 严格落在边界上；
- 凸多边形性质保证 $t_{\text{exit}}$ 关于 $p$ **连续**（无 medial-axis 跳变）；
- 方向 $n = d \cdot n_{\text{curr}}$，$d = \pm1$ 由 `target_directions_` 给定，$t_{\text{selected}} = d \cdot t_{\text{exit}}$ 直接送入现有 `t_pos_max/t_neg_min` 极值合并。

### 2.3 安全余量语义

论文式 (26) 用 `d_min > 0` 对碰撞多边形外扩 standoff。本模块等价地把纵/横 margin **先膨胀进自车框** $E$ 再做 Minkowski（多边形各边外移 d ≡ 自车框各向膨胀 d，差别仅角部尖/圆，膨胀法略保守且免圆弧处理）。速度相关侧向 margin、OCC 特殊 margin 均映射为 $E$ 的膨胀量。

---

## 3. 接口说明

### 3.1 输入

| 输入 | 来源 | 说明 |
|---|---|---|
| `X_ref`（`std::vector<State>`） | `AdmmIlqrSolver::Solve()` 的 `reference` | 参考轨迹，提供每步航向（构建自车框）与切/法向 |
| `X_targets`（`std::vector<Position>`） | `ProjectState` 内 `X_hat + λ_x/σ` 的 xy | 待投影的质心目标点 |
| `obstacle_ellipses_` | `GenerateObstacleEllipse[Platoon]` | 过滤后的障碍物（指针、预测、尺寸），本次新增 footprint 与碰撞多边形字段 |

### 3.2 输出

| 输出 | 说明 |
|---|---|
| `admm_data->z_x[i](0..1)` | 投影后的质心 xy（避障平移写回，仅改 x/y，不动 θ/v） |

### 3.3 参数配置

`ConstraintConfig`（`planning_task_config.proto`，`MultiCandiTrajOptimizerConfig.constraint_config`）：

| 参数 | 字段号 | 默认值 | 含义 |
|---|---|---|---|
| `lon_safety_margin` | 1 | 现有 | 纵向安全 margin（膨胀进自车框半长） |
| `lat_safety_margin` | 2 | 现有 | 横向安全 margin 基值 |
| `use_polygon_projection` | 3（新增） | `false` | 开关：`false` 走原椭圆路径，`true` 走碰撞多边形路径 |
| `ego_center_offset` | 4（新增） | `0.0` | 后轴中心→几何中心的纵向偏移；`0` 时等价现状中心假设，核实后配真值 |

代码内硬编码常量（保留）：`kLonSafetyMarginOcc=1.0`、`kLatSafetyMarginOcc=0.2`、速度分段 `v_low=30/3.6`、`v_high=60/3.6`、最小车尺寸 `4.5×1.8`。

---

## 4. 具体实现方案

### 4.1 时序（复用现有调用结构，无额外缓存失效机制）

```
每规划周期、每条候选轨迹：
  AdmmIlqrSolver::Solve()
    ├─ X_ref_ = reference                                  (admm_ilqr_solver.cc:83)
    ├─ GenerateObstacleEllipsePlatoon(...)                 (:115，过滤+预测，不动)
    ├─ [新增] constraints_.BuildCollisionPolygons(X_ref_)  ← 多边形预计算，每候选一次
    └─ ADMM 迭代 × max_admm_iter
         └─ ProjectState → ProjectObstacles                ← 迭代内只做 AABB快筛+Contains+RayExit
```

三角函数、Minkowski 归并全部落在 `BuildCollisionPolygons`；迭代内每个 (障碍物,时间步) 只剩 $O(m)$ 乘加，比现状（迭代内逐点 cos/sin + 2×2 矩阵乘）更省。

### 4.2 Phase 1 — 几何基础库 `collision_polygon.{h,cc}`

```cpp
struct ConvexCollisionPoly {
  std::vector<Position> vertices;   // CCW
  std::vector<Position> normals;    // a_j 单位外法线（预计算）
  std::vector<double>   offsets;    // b_j = a_j · v_j
  double min_x, max_x, min_y, max_y;  // AABB 快筛
  bool valid;                       // 退化（<3顶点或零面积）时 false

  void Finalize();                          // 由 vertices 算 normals/offsets/AABB
  bool Contains(const Position& p) const;   // AABB快筛 + 全部 a_j·p ≤ b_j + eps
  double RayExitDistance(const Position& p, const Position& n) const;  // §2.2 公式
};

// 自车 footprint 角点（相对参考点，已含 margin/中心偏移/反射）
std::vector<Position> BuildReflectedEgoFootprint(
    double theta, double half_len, double half_wid, double center_offset);

// 两凸多边形闵可夫斯基和：按边极角排序归并，O(m+n)，共线边合并
ConvexCollisionPoly MinkowskiSumConvex(const std::vector<Position>& A_ccw,
                                       const std::vector<Position>& B_ccw);
```

实现要点：

1. **Minkowski 归并**：两 CCW 凸多边形各从最低点（y 最小，平局取 x 最小）起，边向量按极角双指针归并；极角差 < 1e-9 视为共线合并。
2. **反射**：`BuildReflectedEgoFootprint` 返回 $-(R(\theta)\cdot corner + o)$，$o = center\_offset\cdot(\cos\theta,\sin\theta)$。
3. **零面积拒绝**：`Finalize` 计算多边形面积，`|area| < 1e-9`（共线/退化）时 `valid=false`，下游 `ProjectObstaclesPolygon` 会跳过（安全侧）。
4. **RayExit 数值保护**：分母下限 `a_j·n > 1e-9`；无有效边（不应发生）返回 0（安全侧，不平移）。

单测 `collision_polygon_test.cc`（gtest，参照 `common/math/polygon2d_test.cc`）：

| 用例 | 方法 |
|---|---|
| Minkowski 正确性（核心） | 随机 300 组位姿 + 网格采样 p：`C.Contains(p)` 与 `Box2d(ego@p).IsOverlap(obs_box)` 逐点一致（`Box2d::IsOverlap` 做 oracle；margin=0 与 >0 各一组） |
| RayExit 正确性 | 出射点代回半平面：min slack ≈ 0（±1e-6） |
| center_offset | oracle 自车框中心平移 offset 后比对 |
| 退化 | Δ航向=0（共线合并）、极小障碍、零面积输入拒绝 |

### 4.3 Phase 2 — 接入 constraint_projection

**（1）数据结构**（`types.h`，`ObstacleEllipse` 增字段，保留 a/b 供回退）：

```cpp
struct ObstacleEllipse {
  const Obstacle* obstacle_ptr;
  double a, b;
  std::vector<State> prediction;
  std::vector<ConvexCollisionPoly> collision_polys;  // [新] per-step，size=horizon+1
};
```

**（2）`BuildCollisionPolygons(const std::vector<State>& X_ref)`**（新公有方法，`Solve()` 在 :115 后调用）：

```
ego_speed = X_ref[0](3)
lat_margin = SpeedDependentLatMargin(ego_speed)                   // 修①：0.3→0.4 消跳变
for each obs in obstacle_ellipses_:
  (lon_m, lat_m) = obs.is_occ() ? (kLonSafetyMarginOcc, kLatSafetyMarginOcc)
                                : (lon_safety_margin, lat_margin)  // 修②：per-obstacle，不泄漏
  footprint = obs.is_occ() && has polygon ? ConvexHull(obs.polygon())（世界系固定）
                                          : bbox_corners(2a × 2b)（逐步位姿）
  for i in 0..horizon:
    ego = BuildReflectedEgoFootprint(X_ref[i](2), 0.5*L+lon_m, 0.5*W+lat_m, center_offset)
    obs.collision_polys[i] = MinkowskiSumConvex(obs_i, ego); .Finalize()
```

障碍物过滤、预测采样（含 0.7·horizon 截断 trick）全部留在 `Generate*` 不动。OCC 凸包用 `Polygon2d::ComputeConvexHull()`。OCC 静态障碍的凸包在世界系固定，一次求出复用所有时间步。

**（3）`ProjectObstacles` 重写**（拆出 `ProjectObstaclesPolygon`，开关分流）：

```
保留：tx/ty_ref 预计算、t_pos_max/t_neg_min/n_curr_arr、末尾合并写回 z_x
for each obs_ellipse:
  DetermineObstaclePassDirection(...)              // 不动
  for i in 0..horizon:
    p = X_targets[i]
    if (!polys[i].valid) continue                  // 退化跳过
    if (!polys[i].Contains(p)) continue            // 替代双支撑函数门控
    if (target_directions_ 无此障碍) continue       // 门控顺序不变
    d = sign(target_directions_[id])
    n = d * n_curr                                  // n_curr 取法同现状（含退化保护）
    t_selected = d * polys[i].RayExitDistance(p, n)
    按 d 正负送入 t_pos_max[i] / t_neg_min[i]        // 极值合并逻辑不动
```

`DetermineObstaclePassDirection`、`ProjectRoadBound`、`ProjectThetaAndVelocity` 全不动。

**逐步投影逻辑详解（配图）**：下图四联对应 `ProjectObstaclesPolygon` 内层的四个关键分支（参考线取水平：切向 `t_curr`、法向 `n_curr` 指向左侧 +）：

![ProjectObstaclesPolygon 投影逻辑](images/projection_logic.png)

- **(a) `p ∈ C`、左避（dir=+1）**：`Contains(p)=true` → 沿 `+n_curr` 射线求交打到边界，`t_selected=+t_exit`，蓝★=推出后的 `z_x`。
- **(b) `p ∉ C`**：`Contains(p)=false` → `continue`，该步 **不平移**（新方案只在真冲突时才动，比旧椭圆更精准）。
- **(c) 同一 `p`、右避（dir=-1）**：沿 `-n_curr` 射线求交，出射距离与方向都不同。方向由 `DetermineObstaclePassDirection` **每障碍物固定一次、跨时间步一致**，不会"这步左、下步右"穿针。
- **(d) 同一步两个同侧障碍物**：各自出射 `t_a`、`t_b`，存的是**极值 `t_pos_max = max`（非累加）** → "N 个同侧共位障碍物 = 1 个"，避免 N× 过度平移。左右两侧分别进 `t_pos_max / t_neg_min`。

**投影方向 = 参考线法向（纯横向），不是垂直于多边形边界**：`n_curr = (-sinθ, cosθ)`，θ 取自 `X_ref[i](2)`（候选参考轨迹第 i 步航向），即参考切向逆时针转 90°。要点：

1. `t_exit` 是"沿横向要挪多远才出多边形"，**不是**点到边界的最短（正交）距离；
2. **逐步局部法向**——弯道上每步方向不同（`n_curr_arr[i]` 逐步存），直线段近似平行；
3. 是**参考轨迹**法向（`X_ref[i]` 航向），非车道中心线 `XYToSL` 法向，跟踪好时两者几乎一致；
4. 仅当 `n_curr.norm() < 1e-3`（航向异常）退化时，才改用障碍物航向法向兜底。

选横向投影而非"垂直于边界的最近投影"的完整理由见 §5.1（保证纯横向、方向一致、连续、可极值合并）。

**（4）开关与回退**：`ProjectObstacles` 开头按 `use_polygon_projection` 分流；`false` 保留整段椭圆路径（仅顺带修 OCC 泄漏 bug），conf 默认 `false`，logsim 验证通过后再翻默认。

### 4.4 Phase 3 — bug 修复 + 编译验证

无论开关状态都修的现存缺陷（见 §5.3）：OCC margin 泄漏、60 km/h margin 跳变。

构建（AGENTS.md）：容器 `x86_dev_pnc_container` 内 `./build.sh -q -a -t Debug` 增量；单目标迭代 `cmake --build /workspace/build_acu-linux-x86_64/pavaro_alog/build --target planning_component -- -j5`（**禁用 `-qm`**）。

### 4.5 验证（Phase 3 之后，logsim A/B）

| 场景 | 关注点 |
|---|---|
| 收费站 OCC（`PLATOON_TOLL_GATE`） | 窄通道通过性（椭圆保守性收益最大处）、不擦碰 |
| 旁车道会车/借道绕障 | 侧向让量更贴身、无 zigzag |
| 斜置/垂直障碍 | 过触发消除、斜向间隙不再低估 |
| cut-in 压线 | 大平移下 ADMM 稳定收敛 |

命令 `./logsim.sh -b <ebag> -p`（回归加 `-d`）。对比指标：逐帧轨迹-障碍最小距离（`Box2d::AccurateDistance`）、ADMM 迭代数/primal residual、单帧耗时、侧向平移 `t_total` 帧间平滑度。

---

## 5. 补充说明

### 5.1 为什么用射线求交而非"最近边正交投影"

腾讯论文本身无投影操作（barrier + 最近顶点锥分解距离）。"最近边正交投影"在 ADMM z-update 里有三个问题，射线求交全部规避：

1. **不连续**：最近边在多边形 medial axis 两侧跳变，质心微动即从侧边跳到前边，破坏 ADMM 收敛；相邻时间步 i/i+1 可能一个往侧推一个往后推，iLQR 跟不上 zigzag。
2. **破坏拓扑一致性**：现有 `DetermineObstaclePassDirection` + `target_directions_` 保证同障碍物所有时间步同侧绕；最近边投影可能不同步投到不同侧（"穿针"轨迹），且无法用依赖共线于 `n_curr` 的 `t_pos_max/t_neg_min` 极值合并。
3. **纵向推移冲突**：投到前/后边等于要求减速，与速度投影、跟车决策打架（platoon 版构建时已过滤 follow 前车，z-update 只应做横向）。

射线求交沿 `target_directions_` 既定方向出射，连续、保拓扑、纯横向，且下游合并逻辑一行不改。附带收益：现状平移量用椭圆全宽 `lat_support`（不随纵向位置收窄），射线求交在障碍物纵向端部随八边形斜角自然收窄，避让更贴身。

### 5.2 坐标与参考点

- bicycle model 为后轴运动学模型（`θ̇ = v/L·tanδ`，`bicycle_model.h`），状态 (x,y) 为后轴中心。现有椭圆投影按几何中心对称展开 `truck_l_half`，存在约 `(0.5·length − back_overhang)` 的纵向系统偏差。
- `ego_center_offset` 用于修正此偏差：`0` 时保持现状行为（独立开关，不阻塞主线），核实候选轨迹生成端 (x,y) 语义后再启用并单独验证。
- 反射（§2.1）：C-space 障碍严格为 $O \oplus (-E)$，非中心对称自车框必须反射。

### 5.3 顺带修复的现存 bug（无论开关状态）

1. **OCC margin 泄漏**（原 `ProjectObstacles` 循环内）：现有实现遇 OCC 障碍即改写 `truck_l_half/truck_w_half` 且不复原，导致**排在 OCC 之后的普通障碍物侧向 margin 被错误缩成 0.2 m**。改为 per-obstacle 局部变量修复（新旧路径都受益）。
2. **60 km/h 侧向 margin 跳变**：现有插值 `base + (v−v_low)/(v_high−v_low)*0.3`，但 v≥v_high 时取 `base+0.4`，v=v_high 处从 base+0.3 跳到 base+0.4，不连续。修正插值系数 0.3→0.4（提取为 `SpeedDependentLatMargin`）。

### 5.4 可选扩展（不进首期）

1. **挂车**：`is_trailer_jointed()` 时增加挂车第二 box（航向首版近似取自车航向），每障碍物两组碰撞多边形，`t_selected` 取更大者。替代现有注释掉的加长单框方案。
2. **非凸 OCC 凸分解**：Hertel-Mehlhorn 分解后逐块 Minkowski，`Contains` 取或、出射距离沿射线取最远出点。
3. **不确定性膨胀**（论文 MRR 轻量版）：footprint 按时间步以预测协方差/经验线性增长膨胀，替代现有 min-dims/0.7 截断 trick。
4. **迭代间航向重建**：ADMM 外层用最新 y-update 航向重建自车框（当前 ±18° 航向约束下增益有限）。

### 5.5 风险与回滚

| 风险 | 等级 | 对策 |
|---|---|---|
| 让量变小后擦碰 | 中 | margin 语义 1:1 迁移；A/B 最小距离把关；开关默认 false 随时回退 |
| 端部让量收窄→擦角 | 低 | margin 已含在 Minkowski 内；斜置时八边形斜角天然圆润 |
| cut-in 深嵌入 t_exit 突变 | 低 | 现状同样存在（lat_support 全额平移），非新增；必要时加平移限幅 |
| Minkowski 数值退化 | 低 | 共线合并 + 零面积拒绝 + 单测退化用例；RayExit 失败返回 0 走安全侧 |
| center_offset 语义错 | 中 | 独立配置默认 0（=现状），核实后单独启用验证 |

---

## 6. 几何正确性验证记录

用**独立 SAT box-overlap oracle**（不复用 `Box2d`，真正交叉验证）对几何库做过校验：核心恒等式 `p ∈ 碰撞多边形 ⟺ 两 box 相交` 采样 **432,700 点，0 处不一致**；margin 膨胀、center_offset 平移、射线出射点落边界、退化用例（共线合并/极小障碍/零面积拒绝）全部通过。生产库 `libplanning_component.so` 全量增量构建 exit 0、0 error，新符号（`MinkowskiSumConvex`/`BuildCollisionPolygons`/`ProjectObstaclesPolygon`/`SpeedDependentLatMargin`）均在 `.so` 中。
