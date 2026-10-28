# SearchSpaceTask 算法

每帧清空并重算横向可通行 `l`，写入 `ActionWorkspace.search_space.lateral_free_l`。下游 `TrajectorySearchTask` 只在 `lat_search_space` 里采样车身中心目标 `l`。本文件是该算法的依据：改步骤、窗口、占用或 `lat_search` 选取时，先改本文件再改代码。

实现：

- 入口：`SearchSpaceTask::Execute`（`tasks/action/search_space_task.cc`）
- 几何：`BuildLateralFreeLSpace`（`tasks/action/lateral_free_l_space.cc`）
- 产出结构：`LateralFreeLSpace` / `TrajectorySearchSpace`（`common/action/trajectory_response.h`）

`l > 0` 为参考线左侧。坐标是当前车体坐标系：`+x` 向前，原点在牵引车后轴。

## 做什么 / 不做什么

做：

- 用 `/pnc/ref_lines` 的 `LEAD_VEHICLE` 参考线建 Frenet。
- 把**运动障碍**（最多 `t=0..occupied_dynamic_horizon_sec` 预测，默认 2.5 s；行人/自行车用 `occupied_vru_dynamic_horizon_sec`，默认也是 2.5 s；有碰撞时截至首次碰撞后 0.5 s）、**静态障碍**（仅 `t=0` 当前盒子）、**硬路沿**和 **OCC 铁栏杆**投到 `l`，取并集。运动障碍前向窗口为 `max(front_window_min_m, v×0.5s)`；静物、路沿和护栏为 `max(front_window_min_m, v×3s)`（`front_window_min_m` 默认 5 m）。预测障碍必须 `is_debug_obstacle == 1`。
- 在横向域 `[-lateral_domain_m, +lateral_domain_m]`（默认 ±12 m）上求补集，再收成左右各至多一段车身中心搜索区间。

不做：

- 不选 primary、不看风险账本、不开关刹车 / 转向权限。
- 不生成轨迹、不判碰撞、不跟轨迹。
- 不占非铁栏杆 OCC（普通 OCC 多边形仍不进 `occupied`）。
- 不跨帧记忆；每帧整份 `TrajectorySearchSpace` 先清零再填。

不以旧「开盒 / 档位开关 / primary」稿为准；本 Task 只算自由 `l`。

流水线位置：`ResponseActionTask` = `SearchSpaceTask` → `TrajectorySearchTask` → `TrajectoryTrackingTask`。本 Task 只写 `search_space`，不写 `GuardianOutput`。`frame` / `output` / `injector` 任一为空则 `Execute` 返回 `false`。

## 总流程

```mermaid
flowchart TD
  A[清空 TrajectorySearchSpace] --> B[LEAD 参考线降采样]
  B --> C{投影自车与前后保险杠}
  C -->|失败| Z[valid=false + invalid_reason]
  C -->|成功| D[纵向窗 s_min s_max]
  D --> E[硬路沿+OCC铁栏杆占左右外侧 0.5s 窗]
  D --> F["静态障碍 debug=1 仅 t=0，3s 路程窗占 l"]
  D --> G["运动障碍 debug=1 t=0..2.5s（可配），0.5s 窗占 l"]
  E --> H[合并 occupied]
  F --> H
  G --> H
  H --> I["passable = 补集"]
  I --> J["lat_search_space 左右各至多一段"]
  J --> K[valid=true]
```

## 参数

配置只进车身尺度、横向余量与横向域半宽。时域、窗口、采样是代码常量，不要改成配置，除非本文件同时改。

| 量 | 来源 | 当前值 | 用途 |
|---|---|---|---|
| `ego_front_x_m` | `ego_geometry.ego_front_offset_m`，`≤0` 时用兜底 | 兜底 6.521 m | 前保险杠车体 `x` |
| `ego_rear_x_m` | `ActiveRearLongitudinalX` | 见下 | 后保险杠车体 `x`（负） |
| `ego_half_width_m` | `ego_geometry.ego_half_width_m`，`≤0` 时用兜底 | 兜底 1.3 m | 搜索区间内缩 |
| `lat_search_buffer_m` | `lateral_escape.lat_search_buffer_m`，负值当 0 | 0.2 m | 搜索区间内缩 |
| `lat_search_min_width_m` | `lateral_escape.lat_search_min_width_m`，负值当 0 | 0.2 m | 窄于该宽度则丢掉 |
| `lateral_domain_m` | `lateral_escape.lateral_domain_m`，`≤0` 或非有限时用兜底 | 12 m | `occupied`/`passable` 夹到 `[-domain, +domain]` |
| `obstacle_buffer_m` | `lateral_escape.occupied_obstacle_buffer_m`，非有限或负值当 0 | 0.6 m | 静态/运动障碍四边膨胀 |
| `vru_obstacle_buffer_m` | `lateral_escape.occupied_vru_obstacle_buffer_m`，<0 时行人/自行车用 `obstacle_buffer_m` | 1.0 m | 行人/自行车四边膨胀 |
| `front_window_min_m` | `lateral_escape.front_window_min_m`，非有限或负值时用兜底 | 5 m | 前向窗下限 |

后保险杠：已挂挂且 `trailer.enabled` 时

`ego_rear_x = -(tractor_rear_axle_to_hitch + hitch_to_trailer_axle + trailer_rear_offset)`

否则 `ego_rear_x = -ego_rear_offset_m`（`ego_rear_offset_m ≤ 0` 时用兜底 1.454 m）。

| 常量 | 值 |
|---|---|
| 后向窗 `kRearWindowM` | 5 m |
| 前向窗下限兜底 `kDefaultFrontWindowMinM` | 5 m（实际值见 `front_window_min_m`） |
| 运动前向时间 `kFrontWindowTimeSec` | 0.5 s |
| 静物/路沿前向时间 `kStaticFrontWindowTimeSec` | 3 s |
| 运动时域 `lateral_escape.occupied_dynamic_horizon_sec` / `occupied_vru_dynamic_horizon_sec` | 2.5 s / 2.5 s（只采运动障碍；**不要**改成 4 s）；车辆 <=0 回退 2.5 s，VRU <=0 跟车辆相同 |
| 采样 `kSampleDtSec` | 0.2 s（含两端；时域终点不在网格上时补采精确终点，2.5 s 共 14 个：0, 0.2, …, 2.4, 2.5） |
| 参考线抽稀 `kRefSampleStepM` | 2 m |
| 路沿抽稀 `kBoundarySampleStepM` | 2 m |
| 路沿车体 `x` 外扩 `kBoundaryXPadM` | 4 m |
| 投影邻段 `kProjectNeighborSegments` | 3 |
| 每条路沿线点数上限 | 400 |
| 最小区间 `kMinIntervalM` | 1 mm |

`occupied_obstacle_buffer_m` 与碰撞检测用的 `collision.obstacle_buffer_m` 无关。

## 1. 参考线

无 `HasLeadReferenceLine()` → `valid=false`，`invalid_reason="no lead reference line"`。

折线抽稀：丢掉非有限点；与上一点距离 `< 1 mm` 丢掉；中间点距离 `< 2 m` 丢掉；**折线最后一个有限点保留**。`s` 沿折线累加，首点 `s=0`。点数 `< 2` → `"lead reference line too short"`。

投影：用顶点 `x` 做 `lower_bound` 找种子段，只扫种子前后各 3 段。段上最近点夹在线段内。

`l = (dx * (y-py) - dy * (x-px)) / length`

沿 `+x` 前进时左侧为正。参考线折叠或 `x` 非单调时，这个局部投影可能不是全局最近点；不要改成全线扫描，除非本文件同时改。

自车原点 `(0,0)` 投影失败 → `"ego projection failed"`。前点 `(ego_front_x, 0)` 或后点 `(ego_rear_x, 0)` 投影失败 → `"ego bumper projection failed"`。记下 `ego_s_m`、`ego_l_m`。若 `rear_s > front_s` 则对调。

## 2. 纵向窗

`v = |SpeedMpsOr(0)|`。运动障碍使用 0.5 s 路程窗；静物、硬路沿和护栏使用 3 s 路程窗。两类窗口的前延下限均为 `lateral_escape.front_window_min_m`（默认 5 m）。`occupied` 是 `l` 并集，不是逐 `s` 走廊。

```text
window_front        = max(front_min, v * 0.5 s) # 运动；debug 的 window_front_m
static_window_front = max(front_min, v * 3 s)   # 静物、路沿和护栏
s_min               = rear_s - 5 m
s_max               = front_s + window_front
static_s_max        = front_s + static_window_front
```

`window_back_m` 固定记 5。`v=10 m/s` 时运动前向是 5 m，静物/路沿前向 30 m；低速时前延下限为 front_window_min_m（默认 5 m）。

路沿先按车体 `x` 预滤，再按 `s` 过滤（使用静态窗口）：

```text
x_min = min(rear_x, front_x) - 5 - 4
x_max = max(rear_x, front_x) + static_window_front + 4
```

## 3. 占用

`occupied` 是时域并集，不是逐 `s` 走廊。

### 3.1 硬路沿

线满足其一即当路沿：`source` 含 `road_boundary`，或 `type` 含 `ROAD_BOUNDARY` / `CURB` / `GUARDRAIL`。

点：有 `has_boundary_type` 时只留硬边界（`1=CURB, 2=BARRIER, 3=NATURAL, 5=DITCH`；`0=NONE`、`4=VIRTUAL` 丢掉；缺类型当硬）。没有点类型时，整线已是路沿则保留。

沿折线每 2 m 取一点，只发 `x ∈ [x_min, x_max]` 的点，每条线最多 400 点。再投影，只留 `s ∈ [s_min, s_max]`（短窗，不是静物 3 s 窗）。

整窗合成左右各一段，取离 `l=0` 最近的样本：

- 左（`l ≥ 0`）：占用 `[min l, +domain]`
- 右（`l < 0`）：占用 `[-domain, max l]`

某一侧没有样本就不占该侧。路沿是「从最近边界直到横向域外沿」，不是一条窄带。

OCC 铁栏杆走同一套左右外侧占用（同一短窗、同一最近 `l` 并集），不另开一段：

- 只读 `processed_occ_polygons` 里 `IsOccGuardrail`（`type=3` 且 `sub_type=28`，感知 BARRIER / ST_BARRIER）。折线至少 2 个有限点。
- 按路沿同样每 2 m 抽稀、`x` / `s` 短窗过滤。
- 其它 OCC 多边形**不占**。

### 3.2 预测障碍（processed）

障碍来源：只读 `processed_prediction_obstacles`。没有 processed（标志为假或列表为空）时不占预测障碍，**不回退**到原始 `prediction_obstacles`。**只占 `is_debug_obstacle == 1`**（0 保留、2 被过滤都不占）。不另卡 `fusion_state`。盒子四边都加 `obstacle_buffer_m`。

#### 静态（`is_static`）

只算 **`t = 0` 当前帧**，窗用 `static_s_max`：

1. 位姿用当前 `x/y/heading`（等价于 `SampleMovingPose(..., 0)`）。
2. 四角投影到参考线；**不做** `s -= v·t` 回绕（`t=0` 时回绕本就是 0）。
3. 只统计 `s ∈ [s_min, static_s_max]` 的角。至少一个角在窗内，才占用 `[min l, max l]`。
4. 夹到 `[-domain, +domain]`，宽度 `< 1 mm` 丢掉。

不在 `t > 0` 上采样，即使目标带速度/预测轨迹也不按未来位姿扩大占用。远处停着的车靠 3 s 路程窗进占用，不靠把 `kHorizonSec` 拉长。

#### 运动（`!is_static`）

每个运动障碍单独确定采样终点 `t_end`：

- 复用上游统一碰撞检测写入的 `collision_info`。当 `has_collision == true` 且 `ttc_sec` 为有限非负数时，`t_end = min(2.0, ttc_sec)`；这是自车预测与横摆角速度预测合并后的该障碍最早碰撞时间。
- 无碰撞或碰撞时间无效时，`t_end = 2.0`。不新增碰撞检测，也不使用其他障碍的 TTC 裁剪本障碍。
- 从 `t=0` 开始按 `0.2 s` 采样，包含 `t_end`。终点不在采样网格上时，将首个超过终点的网格采样替换为精确 `t_end`，随后停止。`ttc_sec=0` 时只保留当前占用。
- `horizon_sec` / `sample_count` 仍记录两类时域中较大者及其网格点数（默认 2.5 s / 14），不代表每个障碍实际都采满。

每个 `t ∈ {0, 0.2, …, t_end}`：

1. 位姿：取概率最高且非空的预测轨迹。`t` 在首点之前用首点；在末点之后用末速度沿末航向外推；中间线性插值位置，航向按 `NormalizeAngle` 插值。没有轨迹时用常加速度：`x + vx t + ½ ax t²`（`y` 同理），航向用当前 `heading`。
2. 盒子：四边各加 `obstacle_buffer_m`。半长 `= length/2 + buffer`，半宽 `= width/2 + buffer`。
3. 四角投影到参考线。**回绕加在 `s` 上，不加在车体 `x` 上**：`s_rel = s - v * t`。AES 之后参考线相对车头有偏航，减 `x` 会把 `v t sin(heading)` 漏进 `l`。
4. 只统计 `s_rel ∈ [s_min, s_max]` 的角（短窗）。至少一个角在窗内，才占用这些角的 `[min l, max l]`。窗内一个角都没有则本时刻不占。
5. 夹到 `[-domain, +domain]`，宽度 `< 1 mm` 丢掉。

截至 `t_end` 的时域内只要某一时刻进窗，该 `l` 就进入并集。首次碰撞时刻的占用保留，碰撞后的预测占用不再扩大搜索限制。`t=0` 在窗外、截止前会进来的运动障碍要占。不信配置时域（默认 2.5 s）之后的切入口。此截止仅用于搜索空间占用，不截断下游候选碰撞检查使用的障碍预测轨迹。

## 4. 合并与补集

`occupied` 按 `l_min` 排序。相邻区间间隙 `≤ 1 mm` 则合并。

`passable` 是 `occupied` 在 `[-domain, +domain]` 上的补集，含被路沿和障碍切出的全部空隙。远处空隙留在 `passable` 里给调试，不进搜索。

## 5. lat_search_space

车身中心可放置的 `l`。左右各至多一段。

内缩量 `inset = half_width + lat_search_buffer`。区间变成 `[a+inset, b-inset]`，宽度 `< lat_search_min_width` 则丢掉。

两条路径，先看有没有跨 0 的 `passable`（`l_min < 0` 且 `l_max > 0`）：

1. **有跨 0 间隙**：只对这一段整段内缩，再在 `l=0` 切开。先内缩再切开，车身中心仍可以贴着 0。跨 0 时不另收左右更远的空隙。
2. **没有跨 0 间隙**：右侧取 `l_max ≤ 0` 里 `l_max` 最大的一段（离 0 最近），左侧取 `l_min ≥ 0` 里 `l_min` 最小的一段，再各自内缩。同侧更远的空隙留在 `passable`。

内缩后某一侧太窄可以只有一段，或两段都空。`lat_search_space` 为空时 `valid` 仍可为 `true`；空搜索交给 `TrajectorySearchTask` 走仅刹车，不要在本 Task 里改 `valid`。

## 6. 下游契约

`TrajectorySearchTask` 只消费：

- `valid == false`：不采样。
- `lat_search_space`：采样 `(target_l - ego_l_m)`，`l>0` 为左。
- `TargetLInLatSearchSpace`：跟随目标 `l` 是否仍落在这些闭区间里。

`passable` / `occupied` 不参与选偏移。不要在 Search 里重算自由 `l`，也不要在本 Task 里写选定轨迹。

## 失效

| `invalid_reason` | 条件 |
|---|---|
| `no lead reference line` | 没有 LEAD 参考线 |
| `lead reference line too short` | 抽稀后少于 2 点 |
| `ego projection failed` | `(0,0)` 投影失败 |
| `ego bumper projection failed` | 前或后保险杠投影失败 |

失效时不填占用和搜索区间。其余几何算完即 `valid=true`，包括 `lat_search_space` 为空、没有路沿、没有运动障碍。没有占用时 `passable` 为整段 `[-domain, +domain]`。
