# 总原则（所有预警共用）

1. Safety Guardian 多数通道是预警：条件满足就亮灯、写账本；不直接接管。
2. 报警消失后默认还会保持约 1 秒（`risk.min_alarm_hold_sec`），避免闪一下就灭。
3. 同目标连续确认：帧间隔超过约 1 秒、断档、时间回退、目标消失，会清计数重来。
4. 普通感知障碍物 `tracking_times` 不够（须严格大于 2）时，最高只能 WARNING；OCC、道路边界、护栏、独立编队领航车不限。

---

# 一、前向类

三路共用同一套「报警门 → `GradeTtcAndDecelProximity` 定级」骨架（`AssessFrontVehicleRisk` / VRU 等价实现）：命中任一门即亮 WARNING 起，再按间隙 / 所需减速度 / 重叠 TTC 或关系升 IMMINENT。写出的 Evidence 在 `gate` 旁带上本帧定级三臂 `ttc_hit` / `gap_hit` / `decel_hit`（仿真标题和详情都显示；三臂都 false 则停 WARNING）。逆行通道不定这三项。数值以现网 `safety_guardian.conf` 为准。

公共：

| 项 | 现网值 / 口径 |
|---|---|
| 自车速 | 须严格 > `min_ego_speed_mps=0.2` |
| TTC 口径 | 报警门只用 `collision_info.ttc_sec`（车身重叠合并结果）。定级里的 soft_near 才用软 TTC |
| 升级 TTC | 定级 `ttc_hit` / `side_ttc_ok` 等用的「升级 TTC」= min(主轨迹命中 TTC, 可信的 YawRate 命中 TTC)。主轨迹（PREDICTED）命中任意 TTC 都可信；YawRate 命中：本帧有中心线或 lead 历史（path κ）时不截断，**都没有**（裸恒 ω）时须 ≤ `collision.yaw_rate_no_kappa_upgrade_horizon_sec=1.5` 才参与升级。报警 WARNING 仍可用更晚的 YawRate 命中 |
| 双轨碰撞搜窗 | 主未来轨迹 `collision.future_trajectory_horizon_sec=5.5`；YawRate 遍 `collision.yaw_rate_collision_horizon_sec=5.5`（实际取二者较小值；OCC 同为 5.5） |
| 风险碰撞 buffer | `collision.*_buffer_m_by_speed` 按自车速查绝对有效值（现网 0/5/15/30 kph：ego 0.10/0.10/0.10/0.20，truck 0.15/0.15/0.20/0.30）；空表回退标量 `ego_geometry.collision_buffer_m` / `collision.*_obstacle_buffer_m`。与 `lateral_escape.planning_*_buffer_add_*`（只喂 planning clear、只能往上加）分工 |
| `d_s` 表 | `lon_brake.safety_dist_speed_kph` × `safety_dist_m`（0/10/20/40/60/80 kph → 3/3/3/3/4/4.5 m）；领航目标查表后再 −0.5 m（低速有效约 2.5 m） |
| `decel_gain` / `response_time` | 1.2 / 0.5 s（算 `a_req`） |
| 间隙门 | `gap < d_s`（`BumperGapInsideSafetyDist`） |
| 领航远界 `front_driving_clamp_to_lead` | **现网 false**。开着时目标不得比领航车盒入口更远才算前碰命中；关则远界判断恒真。算法见 §0 |
| 自车安全轨迹 | 见文末「自车轨迹」：接管+规划 → 规划几何；未接管 → **等于本帧 YawRate 最终结果**（含 κ）；逃逸路径可覆盖安全轨 |

`d_s` 与 `a_req`：刹停余量按自车速插值；`s_brake = gap − d_s − response_time·v_rel`，`a_req` 再乘 `decel_gain`。

---

## 0. 领航远界

前车、前向 VRU、编队领航碰撞共用。开关 `ego_region_map.front_driving_clamp_to_lead`，现网 **false**。关掉时本节三条都不计算，`corridor_lead_ok` / `crossing_lead_ok` 恒真。`corridor_ds` 不查远界。编队领航自己（`is_platoon_lead`）恒放过，领航不能挡住自己；前向 VRU 没有这条例外。

### 0.1 车盒入口 `lead_rear_s`

1. 选领航：只有一辆就用它；多辆取自车前方（纵向 x > 0）里离原点最近的一辆。没有可用位姿，本步失败。
2. 用领航中心、航向（无航向则用自车航向）、长、宽做成有向盒。
3. 沿自车路径找第一次进入这个盒的 path_s，再减去 `front_driving_lead_bound_margin_m`（现网 0）。这个 s 就是 `lead_rear_s`。
4. 路径一直进不了盒，本步失败。失败对下面三条都是放过。

外推（只给横穿碰撞门）：把领航中心沿航向挪 `speed × t`（须 t > 0 且 speed > 0），再按上面第 2–3 步算入口。t ≤ 0 或速度无效时用当前位姿。

### 0.2 目标侧比的 s

碰撞点 `collision_s`：优先 `collision.path_s`（有限且落在 [0, 1e8)）；没有则把碰撞点 xy 投到自车纵距。两点都没有，碰撞类判断挡住。

当前近端面：`FrontObstacleNearSM`。无效则近端面那条判断挡住。

通过条件都是：目标 s ≤ `lead_rear_s`。

### 0.3 三条判断接到哪扇门

| 判断 | 领航位姿 | 目标 s | 接到的门 |
|---|---|---|---|
| `corridor_lead_ok` = `CrossingCollisionWithinLeadRear` | 当前 | 碰撞点 | `corridor_coll_ttc`、`overlap_coll_ttc` |
| `crossing_lead_ok` = `CrossingCollisionWithinLeadRearAtTtc` | 按碰撞 TTC 恒速外推；TTC 无效则 t = 0 | 碰撞点 | `crossing_coll_ttc` |
| `CurrentForwardTargetWithinLeadRear` | 当前 | 当前近端面，不看未来碰撞点 | `corridor_required_decel`、`crossing_required_decel` |

未命中时先看 `corridor_lead_ok`：不过标 `past_lead`。目标还在横穿区且 `crossing_lead_ok` 不过，标 `past_lead_ttc`。

定级里的 `WithPastLeadDecelThreshold` 不是这扇门。近端面已经越过当前领航入口、并且通道配置的 `past_lead_decel_mps2`（前车 / 前 VRU 现网各 4.0）高于原来的减速度门槛时，把本帧 `decel_hit` 门槛抬高。clamp 开着，或目标就是领航时，不抬。

---

## 1. 前向车辆碰撞

1. 只认车辆；
2. `IsOncomingVehicle`（车辆 ∧ 目标速度 ≥ 1.0 m/s ∧ 对向航向差 ≥ 150°，不含前方区/碰撞 TTC）为真 → 整段跳过，交给逆行通道。
3. 报警门优先级（命中后 stamp 的 `gate`）：`corridor_ds` > `corridor_coll_ttc` > `corridor_required_decel` > `crossing_coll_ttc` > `crossing_required_decel` > `overlap_coll_ttc`。
4. 连续约 2 帧；**WARNING 与 IMMINENT 分计**（`confirmation_` / `imminent_confirmation_`）：IMM 未攒满帧时先压回 WARNING，WARNING 帧不给 IMM 攒进度。
5. 同帧可保留多个已确认目标的证据（代表目标优先，其它已确认目标仍入账，避免更强制动需求被丢掉）。

### 1.1 报警门（OR，满足一路即 hit）

| 项 | corridor_ds | corridor_coll_ttc | corridor_required_decel | crossing_coll_ttc | crossing_required_decel | overlap_coll_ttc |
|---|---|---|---|---|---|---|
| 区域 | 行驶区 `front_driving_area` | 行驶区 `front_driving_area` | 行驶区 `front_driving_area` | 横穿 `left/right_crossing_area` | 横穿 `left/right_crossing_area` | 非走廊 ∧ 非横穿 |
| 接触 | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR |
| 碰撞 TTC | | TTC < `ttc_sec=3.5` | 不要求 | TTC < 3.5 | **须** TTC < 3.5 | TTC < 3.5 |
| 横向 / 近距 | `BumperGapInsideSafetyDist`（细则见表下） | | `a_req ≥ 3.5` ∧ req 横向门（现网=当前姿态重叠） | | `a_req ≥ 3.5` ∧ req 横向门 | |
| 航向 | | | | 须 `min < \|hd\| < max`，现网 (15°, 165°)；滤平行/对向只擦横穿区 | | |
| 领航远界（默认关，§0） | 不查 | `corridor_lead_ok` | 近端面 ≤ 当前入口 | `crossing_lead_ok` | 近端面 ≤ 当前入口 | `corridor_lead_ok` |
| 跳过 | | | | | | 非走廊非横穿且（`ego_rear_area` 或左右侧区）→ skip；既无车头碰+TTC 也无 `corridor_ds` → skip |
| gate 标签 | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

未命中时 miss gate（按判定顺序，先命中先记）：

| gate | 含义 |
|---|---|
| `past_lead` | `!corridor_lead_ok`（§0.3；现网 clamp 关，一般不走到） |
| `past_lead_ttc` | 在横穿区 ∧ `!crossing_lead_ok` |
| `crossing_heading` | 在横穿区 ∧ 航向不在 `(15°, 165°)` |
| `coll_ttc` | 无合格重叠碰撞 TTC（`!collision_ttc_ok`） |
| `fail_gates` | 以上均未命中时的默认标签 |

`corridor_ds` 近距细则（上表「横向 / 近距」列）：

1. `gap = FrontHardBrakeGapM`（前杠→目标近端面，须 ≥0）。
2. 横向：当前 Frenet 车身重叠，或已有评估前碰 FRONT/FL/FR。
3. 近距：目标纵向速度比自车严格快过 `corridor_ds_opening_speed_mps=2.7` 时，改为 `gap < corridor_ds_opening_gap_m=2.0`；否则 `gap < d_s`。定级 `gap_hit` **不**走这条 2 m 绝对间隙。

### 1.2 定级（hit 之后 → WARNING / IMMINENT）

资格（不过则停 WARNING）：定级内 `BumperGapInsideSafetyDist`（近距 gap，**不**再强制走廊）**或**（车头碰 ∧ TTC < 报警 TTC）**或** soft_near（无评估碰撞、软 TTC<报警、横向重叠；**无**固定距离门）**或** independent_decel。

「升级 TTC」口径见上文公共表（主轨任意可信；YawRate 无 path κ 时截断 1.5 s）。

| 项 | ttc_hit | gap_hit | decel_hit |
|---|---|---|---|
| severity | IMMINENT | IMMINENT | IMMINENT |
| 条件 | （车头碰或 soft_near）∧ 升级 TTC ≤ `imminent_ttc_sec=2.0`| `side_ttc_ok` ∧ gap < `d_s × 1.0` | （`side_ttc_ok` 或 req 横向重叠）∧ `a_req ≥ 3.5` |
| `side_ttc_ok` | | 当前横向重叠 **或** 升级 TTC ≤ `side_upgrade_max_ttc_sec=2.5`（无重叠的侧方目标靠 gap/decel 升急时要这条；**纯 TTC 升级不受挡**） | 当前横向重叠 **或** 升级 TTC ≤ `side_upgrade_max_ttc_sec=2.5`（无重叠的侧方目标靠 gap/decel 升急时要这条；**纯 TTC 升级不受挡**） |
| past-lead 降门（仅定级） | | | 见 §0 末段，不是报警门 |

### 1.3 关键参数一览

| 键 | 现网 |
|---|---|
| `ttc_sec` | 3.5 |
| `imminent_ttc_sec` | 2.0 |
| `hard_brake_decel_mps2` | 3.5 |
| `side_upgrade_max_ttc_sec` | 2.5 |
| `crossing_heading_min/max_deg` | 15 / 165 |
| `consecutive_frames` | 2（WARN / IMM 分计） |
| `required_decel_use_current_lateral_overlap` | false |
| `corridor_ds_opening_speed_mps` | 2.7（纵向速差须严格大于该值才改近距；≤0 关闭，始终用 `d_s`） |
| `corridor_ds_opening_gap_m` | 2.0（上一条成立时 `corridor_ds` 近距改为 `gap <` 该值；<0 关闭。定级 `gap_hit` 仍按 `d_s`） |

---

## 2. 前向 VRU

### 2.1 报警门（OR）

| 项 | corridor_ds | corridor_coll_ttc | corridor_required_decel | crossing_coll_ttc | crossing_required_decel | overlap_coll_ttc |
|---|---|---|---|---|---|---|
| 区域 | 行驶区 | 行驶区 | 行驶区 | 横穿 | 横穿 | 非走廊 ∧ 非横穿 |
| 接触 | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR |
| 碰撞 TTC | | TTC < 3.5 | 不要求 | TTC < 3.5 | TTC < 3.5 | TTC < 3.5 |
| 近距 / 减速度 | `BumperGapInsideSafetyDist`：当前重叠或已有评估前碰，且 gap < `d_s`| | `a_req ≥ 3.5` ∧ 当前姿态横向重叠 | | `a_req ≥ 3.5` ∧ 当前姿态横向重叠 | |
| 领航远界（默认关，§0） | 不查 | `corridor_lead_ok` | 近端面 ≤ 当前入口 | `crossing_lead_ok` | 近端面 ≤ 当前入口 | `corridor_lead_ok` |
| gate | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

### 2.2 定级（hit 之后 → WARNING / IMMINENT）

已过报警门后，走与前车相同的 `GradeTtcAndDecelProximity`。现网阈值：

| 参数 | 现网 | 作用 |
|---|---|---|
| `imminent_ttc_sec` | **1.8** | 碰撞/软近距升级 TTC 门；<0 关。前车仍 2.0 |
| `hard_brake_decel_mps2` | 3.5 | 所需减速度升 IMM 门槛 |
| `side_upgrade_max_ttc_sec` | 1.8 | 无当前横向重叠时，gap/decel 升 IMM 还须升级 TTC ≤ 该值；<0 关 |

升 IMM 三臂（或）：

| 臂 | 条件 | 侧向限制 `side_ttc_ok` | 拉开豁免 |
|---|---|---|---|
| `ttc_hit` | （车头碰或 soft_near）∧ 升级 TTC ≤ **1.8** | 不限 | 不受影响 |
| `gap_hit` | bumper gap < `d_s` | 无横向重叠时须升级 TTC ≤ 1.8 | 豁免时关闭 |
| `decel_hit` | `a_req ≥ 3.5` | 无横向重叠时须升级 TTC ≤ 1.8（或 req 横向门已过） | 豁免时关闭 |

三臂都不过 → WARNING。`opening_exempt` 只关掉后两臂。

### 2.2.1 拉开豁免（`opening_exempt`，仅前向 VRU）

意图：慢速自车前，VRU 正在纵向拉开时，不要仅因 gap / `a_req` 升 IMM；若升级 TTC 已 ≤ `imminent_ttc_sec`（现网 1.8），仍可 IMM。

**总开关**：`opening_exempt_min_rel_speed_mps=4.0`；≤0 整套关闭（不判豁免）。

每帧对候选目标算一次；`exempt=true` 时作为 `proximity_upgrade_exempt` 传入定级。进入与保持用**同一套公共条件**，只有相对速度门有滞回：

**公共条件（进入、保持都要满足）**

| 条件 | 现网 | 说明 |
|---|---|---|
| 自车纵向车速 | < 20 kph | `opening_exempt_max_ego_speed_kph`；速度取路径纵向投影 |
| 目标加速度有效 | filter 或 `has_acceleration` | 无效直接不豁免 |
| 目标纵向加速度 | > −1.0 m/s² | `opening_exempt_max_target_decel_mps2`：不能比这更急地刹 |
| 前保间隙 | `gap > gap_th` | `gap = FrontHardBrakeGapM` |

间隙门（须 `gap > gap_th`）：

| 量 | 算法 | 现网参数 |
|---|---|---|
| 自车停车距 `d_ego` | `v_ego × t_r + v_ego² / (2 × b_ego)` | `t_r = lon_brake.response_time_sec = 0.5`；`b_ego = lon_brake.inside_safety_dist_min_decel_mps2 = 3.0` |
| 目标刹停距 `d_obs` | `v_obs² / (2 × b_obs)` | `b_obs = opening_exempt_obs_max_decel_mps2 = 6.0`；`b_obs ≤ 0` 时 `d_obs = 0`（视目标瞬停） |
| 间隙门限 `gap_th` | `max(min_gap, d_ego − d_obs)` | `min_gap = opening_exempt_min_gap_m = 1.3` |

**相对速度门（唯一滞回）**，`v_open = v_obs_lon − v_ego_lon`：

| 状态 | 条件 | 含义 |
|---|---|---|
| 进入 | 公共条件 ∧ `v_open > 4.0` | `min_rel_speed` |
| 保持 | 公共条件 ∧ `v_open > 3.0` | 阈值取 `min(exit=3.0, min_rel=4.0)` |
| 退出 | 公共条件任一失败，或已豁免且 `v_open ≤ 3.0` | 下一帧可再被 gap/decel 升 IMM |

跨帧：`opening_exempt_ids_` 本帧命中写入 `next_*`，帧末 swap；掉线/不命中即清。

### 2.3 关键参数一览

| 键 | 现网 | vs 前车 |
|---|---|---|
| `ttc_sec` / `imminent_ttc_sec` | 3.5 / **1.8** | 报警 TTC 同；IMM TTC 前车仍 2.0 |
| `hard_brake_decel_mps2` | **3.5** | 同 |
| `side_upgrade_max_ttc_sec` | 1.8 | 前车 2.5 |
| 横穿航向窗 | **无** | 前车有 |
| `consecutive_frames` | 2（WARN / IMM **分计**） | 同 |
| `upgrade_enabled` | true | 前车无此独立开关 |
| `opening_exempt_*` | 见 §2.2.1 | 前车无 |

---

## 3. 编队前车 / 领航碰撞（`PLATOON_LEAD_FCW`）

入口在 `PlatoonSafetyTask`：从 lead topic 建 `is_platoon_lead` 代理障碍，走与前车相同的 `AssessFrontVehicleRisk` + `GradeTtcAndDecelProximity`；HMI **OR** 进 `front_veh_collision_warn` / `front_warn`（不清除本帧前车已亮灯）。

### 3.1 选车与前置门（在报警门之前）

| 项 | 现网口径 |
|---|---|
| 总开关 | `platoon.enabled=true` |
| 自车速 | > 0.2 m/s（在评估后仍检查；不达标 Reset） |
| IPTS / follow_id | `require_follow_ipts_mode=false`：**不强制** IPTS∈{2,3} 与 id 精确匹配；无匹配 id 且仅 1 个 lead 时可单车兜底 |
| lead 新鲜度 | lead topic 须在 `world_model.topic_timeout_sec` 内 |
| 同向 | 先过航向差 ≤ `same_direction_heading_deg=60°`，否则 `miss=not_same_dir` |
| 间隙 | `ResolveLeadGap`：前杠→领航后杠；解析失败则整帧不报 |
| 代理障碍 | 写入 processed（去掉旧 platoon_lead），共用预测碰撞 / 区域图；无区域图时用「前方 ∧ 当前横向重叠」兜底走廊 |

### 3.2 报警门 / 定级（同前车骨架，参数来自 platoon.*）

`LeadRiskConfig` 把 platoon 参数灌进前车 config 再调 `AssessFrontVehicleRisk`。gate 名与前车相同。

| 项 | 领航现网 | vs 普通前车 |
|---|---|---|
| 报警 TTC `warning_ttc_sec` / `ttc_sec` | **2.5** | 前车 3.5 |
| IMM TTC `imminent_ttc_sec` | 2.0 | 同 |
| `hard_brake_decel_mps2` | 3.5 | 同 |
| `d_s` | 表值 **−0.5 m**（`is_platoon_lead`） | 普通障碍用原表 |
| 横穿航向窗 | 继承前车 conf（15°–165°），但领航通常走廊/同向 | |
| `side_upgrade_max_ttc` | 定级**不套**。`grade` 默认 <0，侧向 TTC 门关闭。`LeadRiskConfig` 上虽留着前车 2.5，`Grade` 不读它 | |
| `required_decel_use_current_lateral_overlap` | 强制 false | |
| 连续帧 | 2（WARN / IMM **分计**） | 同 |
| 目标加速度 | 领航用有效上游加速度参与 lon_ca / 定级 | 感知障碍走自身滤波 |
| tracking_times Cap | **不限**（独立编队领航） | 普通障碍 tracking 不够最高 WARNING |

### 3.3 报警门对照（与前车同列）

| 项 | corridor_ds | corridor_coll_ttc | corridor_required_decel | crossing_coll_ttc | crossing_required_decel | overlap_coll_ttc |
|---|---|---|---|---|---|---|
| 条件骨架 | 同前车 | TTC < **2.5** | 同前车 | TTC < **2.5** | 同前车 ∧ TTC < **2.5** | TTC < **2.5** |
| 近距 / 减速度 | 同前车 `corridor_ds`，但 `d_s` 为表值 −0.5。目标纵向比自车快过 2.7 m/s 时改为 gap < 2.0（这两项键从 `front_vehicle_collision` 拷过来） | | `a_req ≥ 3.5` | | `a_req ≥ 3.5` | |
| gate | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

定级三臂：`ttc_hit`（≤2.0） / `gap_hit`（领航 d_s，不走 2 m 开口门） / `decel_hit`（≥3.5）。侧向 TTC 门关闭，无当前重叠也可以靠 gap/decel 升 IMM。

### 3.4 三路横向对比（速查）

| 项 | 前车 | 前 VRU | 领航 |
|---|---|---|---|
| 目标 | 车辆（非逆行） | VRU | lead topic 代理 |
| 报警 TTC | 3.5 | 3.5 | **2.5** |
| IMM TTC | 2.0 | **1.8** | 2.0 |
| 无重叠时 gap/decel 的 TTC 上限 | 2.5 | 1.8 | 关闭（不限 TTC） |
| d_s | 原表 | 原表 | 表 **−0.5** |
| 横穿航向 | (15°,165°) | 无 | 继承前车窗 |
| 拉开豁免 | 无 | 有 | 无 |
| 连续确认 | WARN/IMM **分计** | WARN/IMM **分计** | WARN/IMM **分计** |
| tracking Cap | 有 | 有 | **无** |
| HMI | front_veh + front_warn | front_vru + front_warn | OR 进 front_veh + front_warn |
| RiskType | FRONT_VEHICLE | FRONT_VRU | PLATOON_LEAD_FCW |

---

## 4. 前方盲区

1. 自车速有效区间约 [0, 15] kph；≥15 kph 不报，交给前碰。
2. 只认 VRU。
3. 须在 `front_blind_area`，且 `is_debug` 为 1（主功能）或 2（被过滤）。
4. 两路：停留（连续约 2 帧）或消失（上一帧 debug=1 在盲区、本帧该 id 从处理列表消失 → 当帧可报；仅走出盲区不算）。
5. 同目标本帧已有前碰证据（前车 / 前 VRU / 编队前车）时：不抢 HMI、不写账本。
6. 等级固定 WARNING。

---

# 二、侧向类

## 5. 侧向挤压

1. 补充：有效 imminent 车速表 0/5/15/30 kph → 0.30/0.30/0.35/0.50 m（空表回退 0.50）。
2. A dwell：墙钟严格大于 10 s（`now−first > high_risk_dwell_sec`）。
3. 侧碰接触面仅 L/R/FL/FR（不含 RL/RR）；分级结果直接入账，不再二次压 IMM。
4. Cut-out 判定：三条件同时：① 纵重叠 `ego_front > obs_rear` 且 `obs_front > ego_front`；② `v_ego − v_obs ≥ 2.0` m/s；③ `|v_lat_obs| ≤ 0.4` m/s。
5. Cut-out 退出滞回：原始条件刚断后，按障碍 ID 仍按 cut-out 加严 `cutout_exit_hold_sec`（现网 0.4 s），避免 ContourGap 仍在 [0.30, 0.50] 时 D-IMM 一帧弹回。≤0 关闭。

| 项 | A dwell | B signal | C soft TTC | D-WARN gap | D-IMM gap | E 侧碰 |
|---|---|---|---|---|---|---|
| severity | WARNING | WARNING | WARNING | WARNING | IMMINENT | IMMINENT |
| 区域 | 宽侧带 | 宽侧带 | 宽侧带 ∧ 高危带 | 高危带 | 高危带 | 高危带 |
| 横穿否决 | | | 去横穿航向 (45°, 135°) | 去横穿航向 (45°, 135°) | 去横穿航向 (45°, 135°) | 去横穿航向 (45°, 135°) |
| 纵向拉开 `lon_departing` | | | 完全在前/后方且 bumper 间隙张开 > 0.5 m/s；<br>并排重叠不算纵离 | 完全在前/后方且 bumper 间隙张开 > 0.5 m/s；<br>并排重叠不算纵离 | 完全在前/后方且 bumper 间隙张开 > 0.5 m/s；<br>并排重叠不算纵离 | 完全在前/后方且 bumper 间隙张开 > 0.5 m/s；<br>并排重叠不算纵离 |
| 纵向（牵引车后杠） | | | | | 只看牵引车后杠。<br>没过，且比自车快且横向远离：不升 IMMINENT，不套 0.30。<br>否则没过或纵向未知：与 cut-out 相同的车身加严，<br>车速表再与 0.30 取更小 | 只看牵引车后杠。<br>没过，且比自车快且横向远离：不升 IMMINENT，不套 0.30。<br>否则没过或纵向未知：与 cut-out 相同的车身加严，<br>还要车身 ContourGap ≤ 该最终上限 |
| 间隙 | ContourGap ∈ [0, presence_max_gap_m=1.5] | ContourGap ∈ [0, presence_max_gap_m=1.5] | | ContourGap ∈ [0, warning_gap_m=0.7]；<br>可含同宽前向走廊 | 只比**车身** ContourGap ∈ [0, 车速表]；<br>0/5/15/30 kph → 0.30/0.30/0.35/0.50（空表 0.50）；<br>不含前向走廊 | SideGapM < 1.5。<br>cut-out 和低速都不改 SideGapM |
| TTC | | | ttc_lat ≤ 3.0；<br>(gap−0.1)/v_close；<br>Frenet SL_l_dot； | | | **OR**：① 动态 `SideCollisionTtcLimit`（基线 0.8；未过前杠 0.6；弱内收 0.5；front_driving 可放到 2.0）<br>② FRENET `l_dot` 朝自车 ≥ 0.7 且碰撞 TTC < 2.0。<br>cut-out 和低速都不改 TTC |
| 横向运动 | | | 逼近 ≥ 0.35 | 远离 ≤ 1.0 | | ① 动态臂不要求；<br>② 拟合臂要 `l_dot`≥0.7 |
| 内收角 | | | ≥ 4°（车体+速度）；对向另有左右窗；已在 WARN 占用带则免 | | | |
| 车身加严 | | | | | 车速表再与 0.30 取更小，得到本列最终上限，当：<br>① cut-out；或<br>② 前端没过牵引车后杠，或纵向未知 | 还要车身 ContourGap ≤ D-IMM 的最终上限，仅当：<br>① cut-out；或<br>② 前端没过牵引车后杠，或纵向未知；或<br>③ 非以上情况且自车 ≤10 kph。<br>高于 10 kph、非 cut-out、且前端已过牵引车后杠：不看车身 ContourGap |
| gate | hr_dwell | signal_hr | ttc_lat | warning_gap | imminent_gap | `imminent_coll` / `fit_coll` / `driving_coll` |

## 6. 侧向 VRU

1. Cut-out 进入条件同侧向挤压，`effective_imminent_gap = min(车速表间隙, cutout_side_coll_confirm_gap_m=0.3)`。车速表见下表「间隙」行。

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN |
|---|---|---|---|
| 区域 | 高危带 | 高危带 | 高危带 |
| 接触 | 要：该目标有侧碰，接触区为 L/R/FL/FR | | |
| 间隙 | | VruSideGapM ≤ 车速表；<br>0/5/15/30 kph → 0.30/0.30/0.35/0.50（空表 0.50）；<br>\|SL_l\| − 半车宽 − 目标宽/2 | |
| 横向远离 | | 高危侧 `vel_y_rel` 远离 ≤ 0.5 m/s（静止按 0；逼近仍允许；<0 关闭）。<br>左侧远离 = +vy，右侧远离 = −vy | |
| TTC | 碰撞 TTC ≤ 档位上限；<br>cutout 时还要 gap ≤ 有效 imminent_gap | | |
| 纵向（牵引车后杠） | 只看牵引车后杠。<br>前端已过：TTC ≤ 1.0。<br>前端没过或纵向范围未知：TTC ≤ 0.8 | | |
| 纵向拉开 `lon_departing` | 完全在前/后方且 bumper 间隙张开 > 2.0 m/s；<br>并排重叠不算纵离 | 完全在前/后方且 bumper 间隙张开 > 2.0 m/s；<br>并排重叠不算纵离 | |
| cutout | gap ≤ `effective_imminent_gap` | gap ≤ `effective_imminent_gap` | |
| gate 标签 | imminent_coll | imminent_gap | 1. high_risk；<br>2. `lon_departing` 压回时 lon_depart |

---

# 三、后方 / 逆行

## 7. 后方快速来车

1. 目标：车辆或骑行者（行人/手推车不报）。丢弃仅雷达/未置位 fusion（`fusion_state==2` 或 0）。


2. 同 id 有本通道时，可关掉侧向挤压灯（账本保留）。

| 项 | WARN | IMM |
|---|---|---|
| 区域 | `ego_rear_area` | `ego_rear_area` |
| 同向 | 航向差 ≤ 60° | 航向差 ≤ 60° |
| 偏离意图 | 须先有侧（mask=7：signal \| lead \| path）；目标侧 = 偏离侧 | 须先有侧（mask=7：signal \| lead \| path）；目标侧 = 偏离侧 |
| 接近 | `vel_x_rel` ≥ 0.5 m/s | `vel_x_rel` ≥ 0.5 m/s |
| 间隙 TTC | `gap / vel_x_rel` < `ttc_sec=2.0`（恒速；`gap`=主动后杠→目标前端） | `gap / vel_x_rel` < `ttc_sec=2.0`（恒速；`gap`=主动后杠→目标前端） |
| 碰撞 TTC | 不要求 | 有碰撞且 TTC ≤ 2.0 s（`imminent_ttc_coll_sec`） |
| 升档开关 | | 须 `upgrade_enabled=true` |
| gate 标签 | `gap_ttc` | `gap_ttc`（升 IMM 另须碰撞 TTC ≤ 2.0；`upgrade_enabled` 现网 false） |

## 8. 逆行车辆（对向来车）

1. IMMINENT：仅 FRONT/FL/FR、不在前方行驶区 → 最高 WARNING；
2. 无时序预测轨迹 / 几何无效 → 覆盖度门失败。
3. 前向车辆会主动跳过已构成逆行的目标。

| 项 | WARNING | IMMINENT |
|---|---|---|
| 区域 | 前方行驶区 | **必须**前方行驶区 |
| 碰撞点 | 在区域上 **再或** FRONT/FL/FR | 不设立（不额外卡接触区） |
| 碰撞覆盖度 | 无要求 | ≥20%（自车预测轨迹@ttc × 目标当前框 横向重叠 / 自车宽） |
| 目标速度 | ≥ 1.0 m/s | ≥ 1.0 m/s |
| 对向航向差 | ≥ 150° | ≥ 150° |
| 升档开关 | | 须 `upgrade_enabled=true` |
| 定级 | 碰撞 TTC < 3.0 s | Grade：`a_req ≥ 3.5` **或** 重叠 TTC ≤ 2.5 s |
| gate 标签 | wrong_way_coll | wrong_way_coll |

## 9. 观察员紧急确认（Risk 阶段，可选）

1. 开关：`platoon_safety.observer_emergency_confirm_enabled`（编队段现网默认关；独立打开时生效）。
2. 确认源（OR）：自车双闪上升沿，或领航 `leader_veh_safe_stop_req` 上升沿。
3. 行为：白名单 WARNING 先进 Hold（约 1.5 s TTL）；上升沿且 Hold 非空 → 写 Hold↑IMMINENT 约 3 帧。
4. **障碍物目标否决**（对齐旧 Cap 的后碰/远后距，仅挡按键升急，不改分类 Grade）：
   - 接触区为 `REAR` / `REAR_LEFT` / `REAR_RIGHT` → 不进 Hold、不写 IMM；
   - 或目标中心 `x` 在主动后杠后方超过约 10 m → 同上；
   - `EGO_*`、OCC、解析不到障碍物的证据不受本闸影响。
5. 另有各风险自己的 `upgrade_enabled`：关闭时 Observer 抬高的 IMM 仍会被压回 WARNING（如现网 `rear_fast`、可选 `front_vru` / `side_vru` / 逆行等）。

---

# 四、规划 / 车道类

## 10. 画龙

1. 总门：规划监控开、画龙开；自车速严格 > 约 1.0 m/s。
2. 相对原始 `planning.trajectory`（不用 `control_adjusted`）。
3. 急弯抑制：前瞻约 2 s 内峰 \|path κ\| > 约 0.03（约 R=33 m）→ 跳过 Type B/C，并抑制急打；κ 掉下去后还保持约 2 s。
4. Type A（振荡）：航向误差 ψ、横向误差 l、角点 excess 至少两条同时换向。
   - 一级：至少两通道换向次数 ≥ 2，且该通道峰峰值够大（航向约 ≥5°、横向约 ≥0.4 m、角点约 ≥0.36 m）。
   - 二级：至少两通道换向 ≥ 4（不看峰峰值）；角点单独到 4 次不能升级。横摆不参与 Type A。
   - 配对窗约 6 s、总窗约 14 s、最短半周期约 0.4 s。
5. Type B（joint-mag）：角点 excess 大幅度（warn 约 0.26 m / brake 约 0.30 m，各连续约 2 帧）且 \|yaw\| 大幅度（warn 约 10°/s / brake 约 12°/s，各连续约 2 帧）同时成立。同号偏置持续超过约 1.5 s 不报 joint-mag。有明确转向意图也可抑制。
6. Type C（单次大摆）：三条同时成立才报，仅一级不升级——角点换向 ≥1；当前 excess ≥ 约 0.45 m；近约 2.5 s 内 \|yaw\| 峰 ≥ 约 5°/s。受急弯/意图抑制。
7. 二级升级当前默认关（`sway_upgrade_enabled=false`）：可保留 WARNING，不走二级制动灯，也不走紧急灯确认升级。即使 mag_brake 条件满足，没有 upgrade 开关也抬不上去。

## 11. 压线

1. 自车速 > 约 1.0 m/s。
2. 跟车模式（`TRAJECTORY_FOLLOW` / ipts=2）不判。
3. 相对车道线，边界裕量当前约 0.0 m。
4. 连续压线约 ≥ 2.0 s，或在约 5 s 窗口内累计压线约 ≥ 3.0 s → 报。
5. 采样 \|x\| 上限约 2 m，车道 \|l\| 上限约 5 m。

## 12. 急打转向

1. 自车速 > 约 1.0 m/s；确认时长约 0.2 s。
2. 转速支路：\|手轮角速度\| 超车速查表上限（低速约封 200°/s，更高车速逐步降到约 60°/s）。急弯时转速门限可再乘 κ 系数（最高约 1.5）。
3. 残差支路（有前馈时才比转角）：\|手轮 − atan(L·κ)·转向比\| 超车速查表上限；前馈 κ 用约 1.0 s 前瞻峰 \|κ\|。没有前馈时不比 \|手轮\| 残差，只看转速。急弯残差系数最高约 1.3。相对主控限幅还有约 1.15 裕量，贴边跟踪不报。
4. 画龙急弯抑制打开时，急打也会被抑制。
5. 安全横向输出有效时刷新抑制；释放后还继续抑制约 2 s（`safety_steering_suppress_hold_sec`）。

## 13. 驶离道路

1. 自车速 > 约 1.0 m/s；连续约 2 帧。
2. 当前车身通道：车身顶点相对车道线/freespace 路沿，提前量约 0.15 m；OCC 护栏（type=3/sub_type=28）当前通道提前量约 0.6 m。
3. 预测通道（升级开着才大力用）：按预测车身包围盒估未来越界 TTC；报告窗约 2.5 s 内；升级提前量约 0.15 m。预测默认从 margin/exceed 里扣掉车身 `collision_buffer`（约 0.2 m），按真实轮廓比。预测 OCC 护栏默认关。
4. 双轨迹门控：规划轨迹也参与。主功能无风险时，预测 TTC 要降到约 1.0 s 才允许升级；若横向跟踪误差 \|e\| > 约 0.3 m，主功能不可信，不延缓。规划边界采样 x 回退窗约 1 m（比 yaw-rate 的 5 m 更紧）。
5. 弯道门控：弯里不因「预测 + 小超界」乱升 ELKA；进入半径约 200 m / 退出约 250 m；只压预测越界量 < 约 0.30 m 的情况；更大越界仍可升级。
6. 收费站抑制：站内不报；进站前/出站后约 50 m 内也不报。
7. 领航越界 → 该侧边界不可信：领航越过该侧最内侧边界至少约 0.5 m，则前方约 40 m 窗内该侧边界降可信（有图→无图切换守卫）。
8. 编队低速贴边抑制：编队跟随、自车 < 约 5 m/s、近距领航（前杠间距约 ≤ 20 m）、规划压同侧边界且跟踪误差不大 → 封顶 WARNING，ELKA 不武装。
9. 窄通道抑制：两侧边界都测到、车体仍在中间、两侧余量都 ≤ 约 0.7 m，且不是 freespace/OCC 硬障碍命中 → 直接丢掉驶离（不告警、不写 evidence）；硬障碍仍照常报。
10. 车速低于门限时，检查和 hold 都会清掉，避免旧 CRITICAL 被 hold 带回武装 ELKA。
11. `road_departure_upgrade_enabled` 当前为 true：允许 TTC/紧急灯确认升级及 ELKA 响应。

## 14. 轨迹合法性

1. A 输入：规划 topic 超时约 1.0 s，或无 message / 无 behavior。仅 `HNP_CONTROL`；进入后约有 3 s 宽限；宽限后连续约 2 帧才亮。
2. B 几何：有 planning behavior 才评。点数至少约 2；点非有限，或时间/弧长非单调（允许很小的负增量门槛）→ 当帧报。
3. C 编队跟随（开着）：仅编队跟随 mode=2；采样弧长约 5～40 m 内，规划相对领航参考线横向偏移约 > 1.75 m，连续约 2 帧。
   - 有偏离侧意图（默认只认信号\|领航，mask=3，不含 path/lane）时可抑制；意图消失后还继续抑制约 2 s。
   - 安全横向打方向有效时抑制；释放后还继续约 2 s。
4. 总开关关则整类不报、不写 `EGO_TRAJECTORY_SANITY`。固定 WARNING。

---

# 五、动力学类

## 15. 湿滑路面

1. 开关开；底盘速度有效。
2. 自车速须严格高于约 20 kph（5.555556 m/s）。更低直接 skip，并清零四角滑移计数——避免低速急弯外侧轮速差误报。
3. 每角：`slip = (车速_kph − 该轮速_kph) / 车速_kph`。
4. \|slip\| > 约 20% 时该角计数 +1，否则清零；任一角计数 > 约 5 帧 → 报 `SLIPPERY_ROAD`。
5. 雨刮增益（不单独亮灯）：雨刮状态码匹配高速雨刮，并持续约 ≥ 30 s 后，滑移门限收到约 10%，帧数门限仍约 5。雨刮本身不会单独触发湿滑灯。

## 16. 侧翻风险

1. 开关开；定位有效，横向加速度有效。
2. 质量优先用控制估算（夹在约 1.1～5 万 kg），没有再用 EBS；都没有则用空载质心高度兜底。
3. 质心高度按质量在空载约 1.878 m 与满载约 2.08 m 之间线性插值（质量锚点约 2 万～4.8 万 kg）。
4. `LTR = 2·ay·h / (轮距·g)`；轮距约 1.97 m，g 约 9.8。\|LTR\| > 约 0.4 才算超限（空载大约等价 \|ay\| ≳ 2.1 m/s²）。
5. 还要运动学门：车速绝对值 > 约 1.0 m/s，且 \|横摆角速度\| ≥ 约 0.05 rad/s（压掉直线 IMU 尖峰）。
6. 上述 raw_hit 连续约 2 帧才报 `VEHICLE_ROLLOVER`；中间断了就清零重来。

## 17. 漂移风险

1. 开关开；定位和底盘有效；转向角有效；轴距/转向比有效。
2. 车速 > 约 15 kph。
3. \|横向加速度\| > 约 4.0 m/s²（压变道/匝道误报）。
4. 若转向角速度有效，则 \|转向角速度\| 须 ≤ 约 2.0 rad/s；打方向太猛的帧本帧不计窗。
5. 用自行车模型（含不足转向系数约 0.04）由车速+手轮角算 `yaw_ref`；`yaw_err = yaw − yaw_ref`。
6. 要同时满足：\|yaw_err\| > 约 0.6 rad/s，且不是「同号且 \|yaw\| < \|yaw_ref\|」的不足转向形态。
7. 以上 raw_hit 连续累计约 > 1.5 s 才报 `VEHICLE_DRIFTING`；中间断了清零。

## 18. 制动力不足

刹不住跟踪：

1. 自车速 > 约 1.0 m/s。
2. 有明确制动请求：取控制/SG 更急（更负）的减速度指令；`a_cmd ≤ 约 -0.8 m/s²` 才进跟踪窗。
3. 启动宽限：制动意图上升沿后约 0.3 s（`braking_tracking_grace_sec`）内不累计误差；≤0 可关。宽限结束后再比数值。
4. 拿 `a_cmd` 和定位纵向 `a_meas` 比：若 `a_meas > a_cmd + 约 0.5`（实际比请求弱超过 0.5），开始累计；持续约 > 0.8 s（`braking_tracking_hold_sec`）就报。

---

# HNP / 编队跟随门禁

底盘 `VehicleBodyInfo.hnp_work_status`，枚举与 `pnc::HNPStatus::Status` 相同：0 OFF、1 REJECT、2 READY、3 CONTROL、4 MRM_1、5 MRM_2、6 MRM_3、7 FAILURE。

`IsHnpControl`：字段存在且等于 3。`IsHnpStatusReady`：不是 0 / 1 / 2 / 7，即 3 以及 4 / 5 / 6。字段缺失两者都为假。

| 位置 | 判据 | 成立 | 不成立 | 现网 |
|---|---|---|---|---|
| 运行门禁 `require_hnp_ready_to_run` | `IsHnpStatusReady` | 报警和控制都发 | 流水线照跑；压报警和控制，原因 `hnp_not_ready` | true |
| 制动力不足 | `IsHnpControl` | 可评制动跟踪 | 不评，`skip=non_hnp_control`；清累计与 hold | 开 |
| 画龙 Type A | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 可报 Type A | Clear heading/lat/corner 振荡器，Type A 不报（非 3 或宽限内）；Type B 幅值仍可报；Type C 随 corner Clear | 开 |
| 轨迹合理性 A 输入 | 平台 `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 宽限后连续缺帧才报 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace`，缺帧计数清零 | 开 |
| 轨迹合理性 B 几何 | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 有规划行为才查空轨迹 / 点数 / 非有限 / 时间与 s 单调 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace` | 开 |
| 轨迹合理性 C 跟车一致性 | 不看 HNP。`ipts_function_mode == 2`（编队跟随），且 follow id 有效、有领航参考线、规划点数 ≥ 2 | 比规划轨迹相对领航参考线的横向偏差 | `gate_skip` | 开；跟 HNP 无关 |
| 主动自车轨迹（Ego） | 底盘新鲜且 `hnp_work_status == 3`，并且可用规划点 ≥ 2 | Ego = 规划几何 | Ego = **本帧 YawRate 最终结果**（逃逸路径激活时用逃逸，不跟 YawRate） | 开 |
| YawRate 外推 | 每帧必建，不看 HNP | 车身运动外推；带占用几何 | — | 开 |
| 横摆 κ 外形 | 不看 HNP。`yaw_rate_kappa_blend_enable`（**只塑造 YawRate**） | true：hold 后 smoothstep 往 `v·κ` 收，权重 ≤ w_max；编队 `ipts==2` 且 lead 历史 ≥2 → κ 用领航历史，否则 EM 中心线；都没有则恒 ω | false：全程恒 ω | **现网 true（开）**；直道 hold/blend/w_max=0.4/0.8/0.60，弯中 0.2/0.3/0.92（\|ω\|∈[0.06,0.15] 分档）；κ 路径跨帧 EMA 0.5 s；积分用二次 ω EMA 1.0 s |
| 预测处理 | `IsHnpControl` 且 `message_source` 为 1 或 2 | 领航目标不进 processed，留给编队通道 | 1 / 2 当社会障碍物进碰撞 | 开 |
| 预测转 OCC | `IsHnpControl` 且 `message_source` 为 1 或 2，且 `fusion_state` 为 8 或 10 | 领航目标不进 OCC 多边形 | 1 / 2 仍可进 OCC | 开 |
| 短跟踪升级封顶 | `IsHnpControl` 时 `message_source != 0` 也豁免；`is_platoon_lead` 始终豁免 | 短跟踪不把证据压回 WARNING | 社会目标跟踪次数不够则压回 WARNING | 开 |
| 压线 | 不看 HNP。底盘 `ipts_function_mode_req == 2`（TRAJ_FOLLOW） | `skip_crosslane_in_follow_mode` 为真则跳过压线 | 照常查压线 | 跳过开关 true |
| 出路沿·编队贴边 | 不看 HNP。`ipts_function_mode == 2`，车道几何通道胜出，规划有风险且同侧，跟踪误差可信，领航有效且在前，车速 ≤ 5 m/s，车头距 ≤ 20 m | 严重度封在 WARNING，ELKA 不能升级；HMI 仍报 | 不封顶 | `road_departure_leader_untrust_platoon_enabled = true` |
| 编队安全 | 不看 HNP。`require_follow_ipts_mode` 为真时还要 follow id，且 `ipts` 为 2（编队跟随）或 3（车辆跟随） | 才建领航目标并做编队安全 | 直接返回 | 该开关 false，现网不拿 IPTS 当入口 |
| 跟踪测试 | `tracking_test_use_planning_path` 且 `IsHnpStatusReady` | 跟踪任务跟着规划曲线算 | 不计算、不输出，原因 `hnp not ready` | 测试开关 false，量产不走 |

---

# 自车轨迹（碰撞 / 出路沿共用）

每帧先建 **YawRate**（车身外推），再填 **Ego（安全轨迹）**。

| 轨迹 | 规则（现网） |
|---|---|
| YawRate | 始终车身外推。`yaw_rate_kappa_blend_enable=true`：近端 hold 恒 ω，再往 lead 历史或 EM 中心线 κ 收（权重有上限）；无 κ 路径 → 恒 ω。时域 `max_horizon_sec=4.0`，步长 0.2 s |
| Ego | 接管+可用规划 → 规划几何；未接管 → **拷贝 YawRate 最终结果**；跟随逃逸激活 → 逃逸路径（YawRate 仍单独建） |
| 中心线 | EM 选道几何；用 YawRate 的 v/a/t 标注；也作非编队 κ 源 |

与前向定级的关系：报警门看合并后的 `ttc_sec`；升 IMM 看「升级 TTC」（上表）。无 path κ 时，仅靠 YawRate、且 TTC > 1.5 s 的命中可以撑 WARNING，但不能单独把严重度升到 IMMINENT/控车。
