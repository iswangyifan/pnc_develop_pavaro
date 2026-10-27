# PredictionObstacleProcessTask 算法

每帧从原始 `prediction_obstacles` 生成 `processed_prediction_obstacles`：过滤、车体系运动学、Frenet、纵向 TTC/THW、区域打标、轨迹改写、静/动分类。下游分类预警、碰撞、freespace、`SearchSpaceTask` 读的是这份结果。本文件是该算法的依据：改过滤、富化、卡尔曼、历史拟合、轨迹来源或 `is_static` 时，先改本文件再改代码。

实现：

- 入口：`PredictionObstacleProcessTask::Execute`（`tasks/builders/processing/prediction_obstacle_process_task.cc`）
- 富化：`EnrichPredictionObstacle`（`tasks/builders/prediction_obstacle_enrichment.cc`）
- 轨迹改写 / 静动：`ApplyPredictionTrajectorySourcePolicy`、`IsStaticPredictionObstacle`（`common/world/prediction_obstacle_utils.cc`）
- 产出：`WorldModel.processed_prediction_obstacles`（`common/world/world_model.h`）

坐标与 `EgoState.loc_*` 同一套：Safety Guardian 把定位原点放在自车上，`+x` 向前、`+y` 向左，原点在牵引车后轴。`l > 0` 为参考路径左侧。

## 做什么 / 不做什么

做：

- 按尺寸和融合状态从原始列表筛一份 processed，**不改**原始 `prediction_obstacles`。
- 自车状态有效时，给每个留下的目标补盒子、滤波后的 `v/a`、相对运动、Frenet、`ttc_sec`/`thw_sec`、`region.*`。
- 记下感知原 `vx/vy`，用约 1 s 历史位置（变到本帧自车系）拟合 `fitted_heading`；下游 `vx/vy` 使用原始速率与 `collision.obstacle_direction_source` 指定的方向。
- 按 `maneuver_type` 决定预测折线保留还是改写成原始感知速度的匀速轨迹。
- 重写 `is_static`。感知已经标静的保持静。

不做：

- 不写 `GuardianOutput`、不写 Ledger、不报分类预警。`output` 不读。
- 不判车身碰撞。`collision_info` 留给 `PredictionObstacleCollisionTask`。
- 不画 `EgoRegionMap`。没有有效区域图时 `region` 全假。
- 不处理 OCC。
- 虚拟目标不单独开通道：同一套尺寸门、融合门、卡尔曼、历史拟合、速度开关和本车道判定。`is_virtual` 只作来源标记。

`frame == nullptr` 时 `Execute` 返回 `false`。其余情况返回 `true`，包括没有原始预测、筛完为空、自车状态无效。

流水线：`ContextBuildTask` = `WorldModelTask` → `SceneRecognitionTask` → `PrimaryDriverModelTask` → `EgoRegionMapTask` → **`PredictionObstacleProcessTask`** → `OccProcessTask` → `FreeSpaceTask` → `EgoSafetyEnvelopeTask`。本 Task 要读自车状态、自车历史路径、自车预测路径和区域图，不能提前。

## 总流程

```mermaid
flowchart TD
  A[清空 processed] --> B{有原始预测?}
  B -->|否| Z[清滤波器和 SL 暖启动后返回]
  B -->|是| C[尺寸门 + 融合门]
  C --> D{筛完为空?}
  D -->|是| Z
  D -->|否| E{自车状态有效?}
  E -->|是| F[逐目标富化并修剪跨帧状态]
  E -->|否| G[不富化 不修剪]
  F --> H[按 maneuver 改写预测折线]
  G --> H
  H --> I[标 is_static]
```

富化内部顺序固定，不能对调：

```text
盒子四角
  → 记下 native_vx/vy
  → 更新 1 s 历史并拟合运动方向 fitted_heading
  → 卡尔曼覆盖内部估计并记下 kalman_vx/vy
  → 按 obstacle_direction_source 写 vx/vy
  → native速率两状态滤波，替换切向加速度，保留旧法向分量
  → vel_*_rel / accel_*_rel
  → Frenet SL
  → ttc_sec / thw_sec（仅用新切向加速度投影）
  → region（车身重叠则只留 ego_body_area）
  → 邻道 / 大 |l| 清法向加速度，刷新 accel_*_rel
  → confidence = 80
```

然后才改写轨迹、再标静动。静动看的是**改写后**的折线，以及开关写回后的 `vx/vy`。

## 参数

`prediction_obstacle_processing.*` 与车身尺度进配置。时域、Frenet 窗、切入门、无风险时间是代码常量，不要改成配置，除非本文件同时改。

| 量 | 来源 | 当前值 | 用途 |
|---|---|---|---|
| `static_speed_threshold_mps` | `prediction_obstacle_processing` | 0.2 m/s | 静动：速率上限。负值当 0 |
| `static_prediction_displacement_threshold_m` | 同上 | 0.5 m | 静动：预测位移上限。负值当 0 |
| `drop_radar_only` | 同上 | true | 融合门 |
| `crossing_min_lat_closing_mps` | 同上 | 0.3 m/s | 横穿第二门 |
| `ttc_safety_margin_m` | 同上 | 0.8 m | 软 TTC 从 bumper gap 再减。负值当 0 |
| `kinematic_*` | 同上，见下表 | 见下表 | 车体系常加速卡尔曼 |
| `kinematic_zero_ay_abs_l_m` | 同上 | 2.5 m | 大横向偏移时清法向分量，保留切向加速度；`≤0` 关距离门 |
| `speed_accel.*` | 同上 | 见专项方案 | native速率两状态滤波，提供有符号切向加速度 |
| `obstacle_direction_source` | `collision` | conf **fitted**（C++ 结构体默认 kalman） | 只选方向；速率恒为 `hypot(native_vx,native_vy)`：`native` / `kalman` / `fitted` |
| `history_window_sec` | `prediction_obstacle_processing` | 1.0 s | 拟合用的位置历史窗口 |
| `fitted_min_points` | 同上 | 4 | 少于该点数本帧不采用拟合 |
| `fitted_min_dt_sec` | 同上 | 0.6 s | 首尾时长不够则不拟合 |
| `fitted_min_displacement_m` | 同上 | 0.5 m | 本帧车系下首尾位移不够则不拟合 |
| `ego_front_offset_m` | `ego_geometry` | 兜底 6.521 m | TTC/THW 的前保险杠 |
| `ego_half_width_m` | `ego_geometry` | 兜底 1.3 m | 纵向风险横向门的下限 |
| `future_trajectory_horizon_sec` | `collision` | 5 s | 运动学折线时域。无 config 时代码兜底 8 s |

无 `injector` 时：速度 0.2、位移 0.5、`drop_radar_only=true`，富化用结构体默认，时域用 8 s。

| 卡尔曼量 | 纵向 | 横向 |
|---|---|---|
| `kinematic_min_dt_sec` / `max_dt_sec` | 0.001 s / 0.5 s（两轴共用） | 同左 |
| `jerk_std` | 5.0 m/s³ | 2.0 m/s³ |
| `pos_std` | 0.6 m | 0.4 m |
| `vel_std` | 1.0 m/s | 5.0 m/s |
| `vel_gate` | 8 m/s | 4 m/s |
| `accel_limit` | 6 m/s² | 4 m/s² |

| 常量 | 值 | 用途 |
|---|---|---|
| 尺寸下限 | 1 mm，必须 **严格大于** | 长或宽 |
| 融合：仅雷达 / 未置位 | `fusion_state == 2` 或 `== 0` | 相等，不是按位与 |
| 主功能目标 | `is_debug_obstacle == 1` | 豁免仅雷达门；下游 Ledger 还要求 `fusion_state ≠ 8` 才允许 `≥ IMMINENT` |
| 无风险时间 `no_risk_time_sec` | 25 s | `ttc_sec` / `thw_sec` 上沿 |
| 纵向风险横向门 | `max(ego_half_width, 4 m)` | `\|SL_l\|` |
| 切入横向靠近 | 0.1 m/s | 不进 conf |
| 切入前向速度 | 1.0 m/s | 自车系绝对 `vx`，不进 conf |
| Frenet 局窗 | ±10 m | 相对上一帧 `SL_s` |
| Frenet `\|Δs\|` 上限 | 8 m | 超出则整段重投影 |
| 折线去重 | 0.2 m | 历史路径与预测路径拼接 |
| 运动学采样 `sample_dt` | 0.5 s | `BuildKinematicTrajectory` 默认 |
| 固定置信度 | 80 | 每个富化目标 |
| TTC 加速度忽略带 | `\|a\| < 1e-3` | `SolveClosingTime` 退化为 `gap/v` |
| 间隙 / 靠近判据 | `1e-6` | `kEps` |

`ttc_safety_margin_m` 与分类预警里的 `lat_ttc_safety_margin_m`、碰撞 `obstacle_buffer_m` 无关。

## 1. 过滤

每帧先清空 processed，并把 `has_processed_prediction_obstacles` 置假。

没有原始预测（标志为假或列表为空）：清掉本 Task 上的加速度滤波器和 Frenet 暖启动，返回。不保留上一帧 processed。

对原始列表**按原顺序**逐个：

1. 长、宽各自要有限且 `> 1 mm`。不过则写一条 `WorldModel.issues`，该目标不进 processed。长和宽都不过就两条。雷达丢弃不写 issue。
2. `drop_radar_only` 为真，且 `fusion_state` 为 2 或 0，且 `is_debug_obstacle != 1`：丢掉。`fusion_state == 2|32`（雷达+相机）留。`fusion_state == 4`（仅激光）留，即使 `is_debug_obstacle == 2`。`is_debug_obstacle == 2` 本身不是丢弃条件。

issue：

| `code` | 条件 |
|---|---|
| `PREDICTION_OBSTACLE_LENGTH_INVALID` | 长非法 |
| `PREDICTION_OBSTACLE_WIDTH_INVALID` | 宽非法 |

`target_id` 是障碍 id 的十进制字符串，`metric_name` 为 `length` 或 `width`，`metric_unit` 为 `m`。issue 不进 Ledger。

筛完为空：同样清滤波器和暖启动，`has_processed_prediction_obstacles` 保持假。

原始列表里的虚拟目标走同一套门。虚拟不是豁免。

### 1.1 下游 Ledger：`≥ IMMINENT` 要 `is_debug_obstacle == 1` 且不是纯 OCC

本 Task **不写** Ledger，也不按 debug 旗或 `fusion_state` 丢掉目标。分类预警写入账本时（`AppendClassifiedEvidence*`），两条都要满足才允许 `≥ IMMINENT` / CRITICAL，否则压成 WARNING：

| 条件 | 含义 | 过尺寸/融合门后进 processed | Ledger `≥ IMMINENT` / CRITICAL |
|---|---|---|---|
| `is_debug_obstacle == 0` | reserve | 可以 | **否** |
| `is_debug_obstacle == 1` | 主功能目标 | 可以；豁免仅雷达门 | **还要** `fusion_state ≠ 8` |
| `is_debug_obstacle == 2` | 被过滤目标 | 可以 | **否** |
| `fusion_state == 8` | 仅 OCC（相等，不是按位与） | 可以 | **否**，即使 debug=1 |
| `fusion_state == 8\|32` 等 | OCC 还叠了别的传感器 | 可以 | 跟 debug 旗走 |

几何再近、TTC 再短，debug 0/2 或纯 OCC 也不能开横搜 / 叠刹 / 仅刹那些看 IMM+ 的门。分类告警灯（WARNING）仍可亮。OCC 多边形碰撞、规划晃动、动力学诊断没有这两条，不受限。编队前车 FCW 走 `LeadVehicle` 代理，不走这两条。

## 2. 富化门槛

`ego_model` 有状态且 `EgoState.valid` 才富化。否则跳过盒子、卡尔曼、Frenet、TTC、区域，并清空运动历史、滤波和投影状态；轨迹改写和原逻辑静动分类仍然做。

富化读：

- 自车 `loc_heading`、`speed_mps`、`lateral_speed_mps`、纵向/横向加速度
- `SpeedMpsOr(ego.speed_mps)` 只用于 THW
- `frame.timestamp_sec()` 作为卡尔曼时间
- `BuildEgoFrenetReferencePath`：自车历史（世界系点经 `world_*` 变到车体系）再接 `PredictedTrajectory` 的 path。历史要求 `world_x/y/heading` 有限，否则不要历史
- 有 `HasEgoRegionMap()` 才传入区域图，否则区域全清

Frenet 折线：丢掉非有限点；与上一点距离 `≤ 0.2 m` 丢掉。`s` 沿折线累加后，把 `(0,0)` 的投影 `s` 减掉，使当前车位置为 `s = 0`（历史为负，预测为正）。`(0,0)` 投影失败则不平移，`s` 从折线首点算。点数 `< 2` 时后面的投影失败。

## 3. 盒子

位姿、长、宽都有限才建盒。半长、半宽为 `length/2`、`width/2`（负值当 0）。两边都 `≤ 1e-6` 时退化成中心一个点，不写四角。

否则航向盒，角顺序 FL、FR、RR、RL，写入 `box_lt`、`box_rt`、`box_rb`、`box_lb`。区域相交用这个多边形，不用四角字段。

## 4. 速度：native / 历史拟合 / 卡尔曼

盒子之后、相对速度之前。感知 `vx/vy` 先存成 `native_vx/native_vy`。每个目标（含虚拟）更新 1 s 位置历史并拟合运动方向，然后跑卡尔曼（覆盖内部 `vx/vy/ax/ay`）。最后按 `collision.obstacle_direction_source` 选方向，并使用原始速率写回下游 `vx/vy`。`vel_*_rel`、Frenet 点速、TTC、静动使用这个结果；运动学折线始终用 `native_vx/native_vy`。

OCC 不拟合。下游碰撞/横搜继续只读 `vx/vy`。

### 4.0 历史拟合

按 id 挂在 Task 上（与卡尔曼同生命周期）。使用预测消息时间采样并去重，存储匹配时刻的自车 `world_x/y/heading`、障碍物观测 `(x, y)` 和长宽。自车位姿优先插值，边界最多外推 0.1 s；无法匹配时不积累位置证据。窗口 `history_window_sec`（当前 1 s），超出窗口的点丢掉。不复用 `HistoryTrajectoryTracker`。

历史点变到本帧自车系：

```text
p_w    = R(θ_prev) p_prev + t_prev
p_curr = R(θ_now)^T (p_w − t_now)
```

`θ` / `t` 用观测时间匹配的 `EgoState.world_*`（`loc_*` 是本帧原点，不能拿来做跨帧变换）。最新观测也使用匹配位姿变换到当前自车系。

进入几何和运动学处理前，目标中心、航向、轮廓、上游预测轨迹及速度/加速度向量统一到当前自车系。转换使用原历史链路按目标观测时间匹配的定位；不以 prediction 自带且可能不同步的 `localization_pose` 替换历史位姿。虚拟偏移复制体同样使用自身保留的观测时间。已对齐目标以当前自车位姿存入历史，世界位置和原始观测时间保持不变，避免再次应用旧位姿。此步骤只做空间变换，不推进目标运动、不修改预测轨迹的相对时间。

方向通过整段历史按真实采样时间做最小二乘估计，所有历史点参与回归，不按残差筛点。最终仅保存回归向量的角度 `fitted_heading`，不改变车框航向。历史速率 `history_speed_mps = hypot(x_last - x_first, y_last - y_first) / (t_last - t_first)`，位置先补偿到同一当前自车系，用于最小速度检查及历史动静态确认；方向仍取全点回归结果。XY 二维残差、Frenet 纵横向残差仅作诊断，不用于拒绝拟合；旧配置 `history_fit_residual_gate_m` 保留兼容，但不再生效。

同时满足才采用拟合，否则 `has_fitted_direction = false`：

- 点数 ≥ `fitted_min_points`（4）
- 首尾 Δt ≥ `fitted_min_dt_sec`（0.6 s）
- 首尾位置差速率 × 窗口时长 ≥ `fitted_min_displacement_m`（0.5 m）
- 首尾位置差速率 > `fitted_min_speed_mps`（1.0 m/s），回归方向数值有效且非退化
- 长宽质量门通过：窗口内尺寸变化不超过 `max(history_max_dimension_change_m, history_max_dimension_change_ratio × 最小尺寸)`（当前 0.5 m / 10%）

历史动静态确认使用窗口首尾位置差速率和全窗口最大位移，不再因最新点残差大而拒绝证据。历史静止估计不受方向拟合的最小速度及位移门限制。方向拟合失败时，`fitted` 来源回退 raw `native_vx/vy`。

方向拟合使用位置历史；原始速率来自感知 `vx/vy`。卡尔曼把本帧 `(x, y)` 当同一轴量测，并用雷达速度当观测；两套并行，由开关选方向。

Debug：本帧车系历史折线 `history_ego_frame`、`fitted_heading`、`direction_source`。

### 4.1 车体系常加速卡尔曼

忽略感知 `ax/ay`（含虚拟目标）。滤波器状态是自车系相对量 `(p, v, a)`，纵向、横向各一条。位置量测直接用 `obstacle.x` / `obstacle.y`（当纵向 / 横向），**不再旋转**。速度量测是 `(障碍速度 − 自车速度)` 再按 `loc_heading` 转到自车系。卡尔曼速度量测仍用**本帧感知 native**（拟合尚未覆盖 `vx/vy`）。

`loc_heading == 0` 时位置和速度在同一套车体系里。`loc_heading != 0` 时只有速度旋转、位置不旋转；不要改成两边都转，除非本文件同时改。

`dt = timestamp − 上帧时间`。

- 没有上帧、时间戳非有限、`dt < 0` 或 `dt > kinematic_max_dt_sec`：两轴重新初始化。
- `0 ≤ dt < kinematic_min_dt_sec`：不做预测，仍用本帧量测更新。

### 4.2 初始化

`a = 0`。速度量测有限且绝对值 `≤ vel_gate` 才用作初速，否则初速 0。

```text
P00 = max(pos_std², 0.01)
P11 = max(vel_std², 0.25)
P22 = max(0.25 * accel_limit², 1)
```

非对角为 0。

### 4.3 预测

常加速：`p += v dt + ½ a dt²`，`v += a dt`，`a` 保持。过程噪声是白加加速度，`q = jerk_std²`。纵向 `jerk_std=5`、`vel_std=1.0`，让 `a` 更快跟上前车减速（感知几乎不给 `ax`）；横向仍用 2.0 / 5.0，避免邻道抖动。

```text
Q00 = q dt⁵ / 20    Q01 = q dt⁴ / 8    Q02 = q dt³ / 6
Q11 = q dt³ / 3     Q12 = q dt² / 2    Q22 = q dt
```

`Q` 对称。协方差用 Joseph 形式在更新里改写。

### 4.4 更新

位置：有限就更新，量测噪声 `pos_std²`。

速度：有限且 `|z_v − 当前 v| ≤ vel_gate` 才更新，量测噪声 `vel_std²`。门控失败则本轴本帧不融合速度。

然后把 `a` 夹到 `±accel_limit`。`accel_limit ≤ 1e-6` 时不夹。

### 4.5 写回

旧XY滤波器里的 `v/a` 是相对自车的。先加回自车速度、加速度，再按 `loc_heading` 转回定位系，写出内部 `vx/vy/ax/ay`。这些是中间估计：下一步重建native速率，随后切向加速度由新模型替换，最终有效性也由新模型决定。

### 4.6 开关写回 `vx/vy`

`collision.obstacle_direction_source`：

| 值 | `vx/vy` |
|---|---|
| `native` | `native_vx/vy`（感知原值） |
| `kalman` | 原始速率 × CA 滤波速度的单位方向（**默认**） |
| `fitted` | 原始速率 × 历史拟合速度的单位方向；未拟合成功则退回 `native_vx/vy`，`direction_source` 标记为 `native` |

原始速率统一为 `hypot(native_vx, native_vy)`；方向向量退化时回退原始速度向量。
感知速度、Kalman诊断速度、历史方向独立保留。`direction_source` 记下实际采用的方向来源。
Frenet/XY 历史预测也使用原始速率：Frenet 按拟合路径的 XY 弧长推进，XY 使用拟合方向匀速推进。
`frenet_fit.s_dot/l_dot` 仍显示历史回归值，不代表最终预测速率。
历史跳变修正缓存的世界系趋势向量也采用原始速率与拟合方向。
虚拟目标走同一套开关，不强制 `native`。

### 4.7 Native速率与切向加速度

每个目标单独维护 `[v, a]` 两状态滤波，唯一速度观测为
`hypot(native_vx, native_vy)`，时间使用目标测量时间，重复观测不更新。
内部滤波速度只用于估计，不替换当前native速率。减速的 `a` 为负值，匀速转弯不因方向变化产生切向加速度。

按选定运动方向 `θ = atan2(vy, vx)`，保留旧向量的法向分量 `a_n`，
使用新切向估计 `a_t` 重建 `ax = a_t cosθ − a_n sinθ`、
`ay = a_t sinθ + a_n cosθ`。初始化/重置/异常观测期间 `a_t = 0` 且
`has_acceleration = false`；第二个有效观测起才允许使用估计。
软TTC、纵向所需减速度、纵向动作与常减速门控只使用 `a_t` 的方向投影。
完整方程、参数、计算代码和可视化见 [Native速率两状态Kalman](native_speed_acceleration_kalman.md)。

然后才算相对量：

```text
vel_x_rel, vel_y_rel = 自车系(障碍速度 − 自车速度)
accel_x_rel, accel_y_rel = 自车系(障碍加速度 − 自车加速度)
```

每个目标都写这四项，包括虚拟。

## 5. Frenet

参考路径是第 2 节拼出来的那条，不是 `/pnc/ref_lines`。投影取折线上最近线段，参数夹在线段内。左侧为正：

```text
l = err · (-ty, tx)
```

`SL_s_dot` = 障碍速度在其所在位置的路径切向上的绝对分量，不减路径点速度。`SL_l_dot` = 障碍速度在左法向上的分量（不减路径横向速度）。`path_heading = atan2(ty, tx)`。

有上一帧 `SL_s` 时，先只在 `[prev − 10 m, prev + 10 m]` 里投影。结果有限且 `|s − prev| ≤ 8 m` 才接受；否则整段重投影。成功则暖启动写成新 `SL_s`；失败则删掉该 id 的暖启动。没有暖启动时直接整段投影。

不要改成每帧全线扫描作为唯一路径，除非本文件同时改。局窗是为了折线打结时不被远处更近的一段吸走；`|Δs|` 过大则认为 id 跳变或横穿，放弃局窗。

## 6. 纵向 TTC / THW

没有成功的 Frenet，或 `SL_s` / `SL_l` / `SL_s_dot` 非有限：`ttc_sec = thw_sec = 25`。

否则沿路径：

```text
heading_rel = Normalize(obstacle.heading − path_heading)
half = |L/2 · cos(heading_rel)| + |W/2 · sin(heading_rel)|
gap = SL_s − max(0, ego_front_offset) − half
```

`gap > 1e-6` 且 `|SL_l| ≤ max(ego_half_width, 4 m)` 才算在前向走廊。不在走廊：TTC 和 THW 都是 25。走廊判定用原始 `gap`，不减安全距离。

在走廊内：

```text
remaining = gap − max(0, ttc_safety_margin)
closing_speed = 自车所在位置的沿路径绝对速度 − SL_s_dot
closing_accel = 自车沿自身位置路径切向的加速度 − 障碍物沿其位置路径切向的新加速度
```

- `remaining ≤ 1e-6`：`ttc_sec = 0`。已经贴进安全距离，不管当前是否在靠近。
- 否则解 `remaining − v t − ½ a t² = 0`（`v = closing_speed`，`a = closing_accel`）。`v ≤ 1e-6` 直接 25，**不看加速度**。`|a| < 1e-3` 用 `remaining / v`。否则取最小正根。结果再夹到 25。判别无正根也是 25。

THW 用原始 `gap`，不用 `remaining`，也不用相对速度：

```text
thw = ego_speed > 1e-6 ? min(25, gap / ego_speed) : 25
```

`ego_speed` 来自 `SpeedMpsOr`。

这里的 `ttc_sec` 不是车身碰撞 TTC。碰撞时刻在 `collision_info.ttc_sec`。

调试日志里的 `gap` 是车体系前向间隙，不写进 `ttc_sec`。不要把存储的 TTC 改成跟日志同一公式。

本步不使用旧XY滤波的法向加速度。

## 7. 区域

无区域图，或区域图 `valid == false`，或盒子空：`region` 全假。

否则障碍多边形与各区域多边形相交（先 AABB，再多边形距离 `≤ 1e-6`）。区域几何见 `docs/safety_guardian/EgoRegionMap区域地图设计说明.md`。本 Task 只打标。

与牵引车或挂车多边形相交：只置 `ego_body_area`，其余标志保持假，不再看盲区、侧向、行驶区、横穿、切入。

否则几何相交直接置：`front_blind_area`、`front_driving_area`、`ego_rear_area`、`ego_left_area`、`ego_right_area`、左右 `high_risk`。这些可以同时为真。

横穿、切入在几何相交之后还有速度门。横向靠近：左侧为 `−vel_y_rel`，右侧为 `vel_y_rel`（`vel_y_rel > 0` 表示相对自车向左）。

| 标志 | 条件 |
|---|---|
| `left/right_crossing_area` | 相交，且该侧横向靠近 `≥ crossing_min_lat_closing_mps`（0.3 m/s） |
| `left/right_front_cut_in_area` | 相交，且该侧横向靠近 `≥ 0.1 m/s`，且自车系绝对前向速度 `≥ 1.0 m/s` |

切入的前向速度是障碍速度转到自车系的 `x`，不是 `vel_x_rel`。

## 8. 清横向加速度

区域打完之后。下面任一成立就删除旧滤波法向分量，保留沿目标运动方向的切向分量：

- 有 Frenet 时 `|SL_l| ≥ kinematic_zero_ay_abs_l_m`；没有 Frenet 时用 `|y|`。阈值 `≤ 0` 则这道门关闭。
- `ego_left_area` 或 `ego_right_area` 为真。侧区门不受阈值 `≤ 0` 影响。

之后重新计算 `accel_x_rel/accel_y_rel`。该抑制不影响匀速轨迹；门控常减速轨迹使用新切向估计，可靠历史几何沿路径减速，几何不完整时直线回退。

然后 `confidence = 80`。这不是感知置信度。

## 9. 轨迹来源

对每条 `prediction_trajectories` 按 `maneuver_type`（与 planning `ManeuverType` 同号）：

| 值 | 名称 | 折线 |
|---|---|---|
| 0 | `UNKNOWN` | 丢掉原折线，改成原始感知速度匀速外推 |
| 1 | `STATIONARY` | 同上 |
| 2 | `MOVING` | 原样保留 |
| 3 | `LEFT_CHANGE` | 原样保留 |
| 4 | `STRAIGHT` | 原样保留 |
| 5 | `RIGHT_CHANGE` | 原样保留 |

整表为空则什么都不写，**不**补一条运动学轨迹。

运动学折线：`probability = 1`，`maneuver_type` 保留原值。采样步长 0.5 s，时域为 `collision.future_trajectory_horizon_sec`（当前 5 s）。时刻 `0, 0.5, …`，最后一点强制为时域终点。

```text
x = x0 + native_vx * t
y = y0 + native_vy * t
v = hypot(native_vx, native_vy)
a = 0
```

`native_vx/native_vy` 在筛选后拷贝感知目标时保存，富化跳过时也可用。
非有限的原始速度分量按 0 处理。运动学预测不使用选用的 Kalman/拟合速度、
`ax/ay` 或 `has_acceleration`，也不预测停车。运动方向始终为
`atan2(native_vy, native_vx)`；速率约 0 时保持 `obstacle.heading`。

## 10. 静动分类

改写轨迹之后，先计算每个 processed 目标的原逻辑静止判定 `legacy_is_static`：

1. 输入时 `is_static == true`（感知 `PredictionObstacle.is_static`）：保持 `true`。不再看速度和位移。
2. 否则同时满足才标静：
   - `hypot(vx, vy) ≤ static_speed_threshold_mps`
   - 所有轨迹点相对当前 `(x, y)` 的最大距离 `≤ static_prediction_displacement_threshold_m`

非有限轨迹点不参与位移。没有轨迹则位移为 0，只看速度。

速度是开关写回后的 `vx/vy`。位移看的是第 9 节之后的折线。`UNKNOWN` / `STATIONARY` 的位移是运动学折线在时域内走了多远，不是感知原始折线。慢目标若 `vx × horizon > 0.5 m`，即使速率 `< 0.2 m/s` 也会标成动。`STRAIGHT` 等保留原折线的，位移只看那些点：5 s 外推再远也不算，只要折线点本身都在 0.5 m 内。

以上两条数值条件都要满足，才由原逻辑判静止。最终分类还使用每个目标的持久状态：

- 原逻辑判静止，立即将目标状态刷新为 `static`，清空运动切换计数。
- 历史满足质量门、速度 ≤0.2 m/s、位置跨度 ≤0.5 m，连续 3 个新采样确认静止。
- 历史满足质量门且速度 ≥0.5 m/s，连续 3 个新采样确认运动；原逻辑仍判静止时优先保持静止。
- 中间速度区间、异常位置、尺寸变化或位姿无法匹配，清空切换计数并保持已确认状态。持续的新观测不会因证据超过 0.5 s 未刷新而重置。
- 目标消失、采样中断、消息过期、时间回退或显式 `Reset()`，重置状态；旧静止状态不能跨这些事件继承。

最终 `is_static = legacy_is_static OR history_is_static`。这里 `history_is_static` 表示目标记忆状态为静止，可以由历史或原逻辑静止确认；`history_motion_state_source` 记录最近确认来源。

## 11. 跨帧状态

挂在 Task 上，不进 `WorldModel`：

- `accel_filters_`：每个 id 的纵、横卡尔曼
- `sl_warm_starts_`：每个 id 上一帧 `SL_s`
- `histories_`：每个 id 的 1 s 位置/尺寸历史、最后观测时间、动静态状态、切换计数和确认来源

`Reset()` 三者都清。虚拟目标和真实目标共用这三张表，按各自 id 建轨（横向偏移拷贝是 `800000 + 原 id`）。

本帧富化成功之后：processed 里没有的 id 删掉。尺寸门或融合门丢掉的 id 因此被修剪。

下面三种情况直接清空，不等修剪：

- 没有原始预测
- 筛完一个不留

自车状态无效的那一帧不修剪、不更新。下一帧自车恢复后，旧 id 的滤波器还在，直到那一帧富化并修剪。

## 12. 下游契约

读 `HasProcessedPredictionObstacles()` / `QueryProcessedPredictionObstacles()`。标志为假或列表为空就是没有 processed。

| 下游 | 读什么 |
|---|---|
| 分类预警 | 只遍历 processed。类型、`region.*`、`SL_s/l`、`vel_*_rel`、`ttc_sec`/`thw_sec`、姿态和 `v/a` 都用本 Task 写好的，现场不重算 |
| `PredictionObstacleCollisionTask` | 只扫 processed，不回退原始列表，复用本 Task 末尾 `SelectCollisionTrajectories` 写入的 `collision_prediction_*`。当前 conf=`history_fit`：优先 History Fit；`lon_ca` 激活时用 `history_*_ca` / `kinematic_ca_lon`；失败回退 native 匀速运动学。选型细节见 [碰撞障碍轨迹来源策略.md](./碰撞障碍轨迹来源策略.md) |
| `FreeSpaceTask` | 只扣 `is_static == true` 的 processed。动态留给碰撞按时间处理 |
| `SearchSpaceTask` | 只占 processed 且 `is_debug_obstacle == 1`，不回退原始列表。`is_static` 只投 `t = 0`，前向路程 `v×3 s`；运动目标在 `t = 0..2 s` 上取样**概率最高的非空**预测折线，前向仍 `v×0.5 s`。另占 OCC 铁栏杆（`type=3`/`sub_type=28`），其它 OCC 不占。`UNKNOWN`/`STATIONARY` 因此走本 Task 的运动学折线（概率被写成 1） |

`FindWorldObstacleById`（轨迹搜索里按 id 找领航）在没有 processed 时会回退原始列表。那是搜索的回退，不是本 Task 的回退。不要在本 Task 里为了搜索去填原始障碍。

`ttc_sec` 是沿 Frenet 的软纵向时间，给分类预警用。车身重叠时刻只认 `collision_info.ttc_sec`。

## 自车无效时留下什么

自车状态无效时，processed 里仍是筛过的拷贝并保留原始速度快照：没有盒子、没有滤波、没有 SL、没有区域、TTC 保持拷贝时的默认 25。轨迹改写和静动仍发生，运动学折线只使用原始速度，不使用感知加速度。
