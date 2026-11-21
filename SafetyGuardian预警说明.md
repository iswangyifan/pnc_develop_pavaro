# 总原则（所有预警共用）

1. Safety Guardian 多数通道是预警：条件满足就亮灯、写账本；不直接接管。
2. 报警消失后默认还会保持约 1 秒（`risk.min_alarm_hold_sec`），避免闪一下就灭。
3. 同目标连续确认：帧间隔超过约 1 秒、断档、时间回退、目标消失，会清计数重来。
4. 普通感知障碍物 `tracking_times` 不够（须严格大于 2）时，最高只能 WARNING；OCC、道路边界、护栏、独立编队领航车不限。

---

# 一、前向类

三路共用同一套「报警门 → `GradeTtcAndDecelProximity` 定级」骨架（`AssessFrontVehicleRisk` / VRU 等价实现）：命中任一门即亮 WARNING 起，再按间隙 / 所需减速度 / 重叠 TTC 或关系升 IMMINENT。数值以现网 `safety_guardian.conf` 为准。

公共：

| 项 | 现网值 / 口径 |
|---|---|
| 自车速 | 须严格 > `min_ego_speed_mps=0.2` |
| TTC 口径 | 只用 `collision_info.ttc_sec`（车身重叠），不用软 TTC |
| 风险碰撞 buffer | `collision.*_buffer_m_by_speed` 按自车速查绝对有效值（现网 0/5/15/30 kph：ego 0.10/0.10/0.10/0.20，truck 0.15/0.15/0.20/0.30）；空表回退标量 `ego_geometry.collision_buffer_m` / `collision.*_obstacle_buffer_m`。与 `lateral_escape.planning_*_buffer_add_*`（只喂 planning clear、只能往上加）分工 |
| `d_s` 表 | `lon_brake.safety_dist_speed_kph` × `safety_dist_m`（0/10/20/40/60/80 kph → 3/3/3/3/4/4.5 m）；领航目标查表后再 −0.5 m（低速有效约 2.5 m） |
| `decel_gain` / `response_time` | 1.2 / 0.5 s（算 `a_req`） |
| `imminent_safety_distance_ratio` | 1.0（`gap < d_s × ratio`） |
| 领航远界 `front_driving_clamp_to_lead` | **现网 false**。开着时：目标不得比领航更远才算前碰命中（见 §1.1「领航远界」）；关则 `*_lead_ok` 恒真 |

`d_s` 与 `a_req`：刹停余量按自车速插值；`s_brake = gap − d_s − response_time·v_rel`，`a_req` 再乘 `decel_gain`。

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
| 横向 / 近距 | `BumperGapInsideSafetyDist`：① `gap = FrontHardBrakeGapM`（自车前保险杠 → 目标近端面，须 ≥0，负间隙/未求不算）；② 横向过门 = 当前 Frenet 车身重叠（`\|SL_l\| ≤ 半宽+目标半宽+buffer`）或已有评估前碰 FRONT/FL/FR；③ `gap < d_s × imminent_safety_distance_ratio`（现网 ratio=1.0；`d_s` 按自车速查表，领航再 −0.5 m）。含义：走廊内已经贴到安全余量内，不必等 TTC | | `HasIndependentForwardDecelRisk`：req 横向门（现网 `required_decel_use_current_lateral_overlap=false` → 用当前姿态重叠）∧ `a_req ≥ hard_brake_decel=3.0` | | `HasIndependentForwardDecelRisk`：req 横向门（现网用当前姿态重叠）∧ `a_req ≥ 3.0` | |
| 航向 | | | | 须 `min < \|hd\| < max`，现网 (15°, 165°)；滤平行/对向只擦横穿区 | | |
| 领航远界（默认关） | | `corridor_lead_ok`（`CrossingCollisionWithinLeadRear`）：用**当前**领航位姿，在自车路径上找「首次进入领航车长宽盒」的 path_s（再减 margin）记为 `lead_rear_s`；目标预测车身碰撞点的 `collision.path_s`（无则用碰撞 xy 投到自车纵距）须 ≤ `lead_rear_s`。无领航 / 路径碰不到领航盒 → 放过；有领航但求不出碰撞 path_s → 挡 | `CurrentForwardTargetWithinLeadRear`：目标**当前**近端面 path_s（`FrontObstacleNearSM`）须 ≤ 当前领航 `lead_rear_s`（不看未来碰撞点） | `crossing_lead_ok`（`CrossingCollisionWithinLeadRearAtTtc`）：领航先按碰撞 TTC **恒速外推**再算车盒入口；TTC 无效则 t=0；碰撞 path_s ≤ 外推后 `lead_rear_s` | `CurrentForwardTargetWithinLeadRear`：目标**当前**近端面 path_s ≤ 当前领航 `lead_rear_s` | `corridor_lead_ok`：碰撞 path_s ≤ 当前领航 `lead_rear_s`（同走廊 TTC 门） |
| 跳过 | | | | | | 非走廊非横穿且（`ego_rear_area` 或左右侧区）→ skip；既无车头碰+TTC 也无 `corridor_ds` → skip |
| gate 标签 | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

未命中时 miss gate（按判定顺序，先命中先记）：

| gate | 含义 |
|---|---|
| `past_lead` | `!corridor_lead_ok`：预测碰撞点已越过当前领航车盒入口（现网 clamp 默认关，一般不走到） |
| `past_lead_ttc` | 在横穿区 ∧ `!crossing_lead_ok`：相对 TTC 外推后的领航车盒仍越过入口 |
| `crossing_heading` | 在横穿区 ∧ 航向不在 `(15°, 165°)` |
| `coll_ttc` | 无合格重叠碰撞 TTC（`!collision_ttc_ok`） |
| `fail_gates` | 以上均未命中时的默认标签 |

### 1.2 定级（hit 之后 → WARNING / IMMINENT）

资格（不过则停 WARNING）：定级内 `BumperGapInsideSafetyDist`（近距 gap，**不**再强制走廊）**或**（车头碰 ∧ TTC < 报警 TTC）**或** soft_near（无评估碰撞、软 TTC<报警、近距≤60 m、横向重叠）**或** independent_decel。

| 项 | ttc_hit | gap_hit | decel_hit |
|---|---|---|---|
| severity | IMMINENT | IMMINENT | IMMINENT |
| 条件 | （车头碰或 soft_near）∧ 升级 TTC ≤ `imminent_ttc_sec=2.0`（对向则用 `risk.oncoming_imminent_ttc_sec=2.5`，本通道已跳过逆行） | 非 opening_exempt ∧ `side_ttc_ok` ∧ gap < `d_s × 1.0` | 非 opening_exempt ∧（`side_ttc_ok` 或 req 横向重叠）∧ `a_req ≥ 3.0` |
| `side_ttc_ok` | | 当前横向重叠 **或** 升级 TTC ≤ `side_upgrade_max_ttc_sec=2.5`（无重叠的侧方目标靠 gap/decel 升急时要这条；**纯 TTC 升级不受挡**） | 同左 |
| soft_near / 固定距离 | soft_near 要 `hard_brake_distance_m=60`；**已评估前碰升级不受该固定距离否决** | | |
| past-lead 降门（仅定级） | | | `WithPastLeadDecelThreshold`：目标近端面已越过领航后界且 conf 配了更大 `front_driving_past_lead_decel` 时，可抬高本帧 decel 门槛（领航自身 / clamp 开着时不调） |

### 1.3 关键参数一览

| 键 | 现网 |
|---|---|
| `ttc_sec` | 3.5 |
| `imminent_ttc_sec` | 2.0 |
| `hard_brake_decel_mps2` | 3.0 |
| `hard_brake_distance_m` | 60 |
| `side_upgrade_max_ttc_sec` | 2.5 |
| `crossing_heading_min/max_deg` | 15 / 165 |
| `consecutive_frames` | 2（WARN / IMM 分计） |
| `required_decel_use_current_lateral_overlap` | false |

---

## 2. 前向 VRU

与前车同骨架，差异：

1. 只认 VRU（行人/骑行等）；**车辆不进**。
2. **无**横穿航向窗（前车才有 `(15°,165°)`）。
3. `hard_brake_distance_m=25`（前车 60）。
4. 独有 **拉开豁免**（`opening_exempt`）：只挡 gap / required-decel 升 IMM，**不挡**碰撞 TTC 升 IMM；WARNING 仍可报。
5. 连续确认**单计**（无前车那种 IMM 独立 confirmation）。
6. 领航远界口径与前车相同（现网同样默认关）。

### 2.1 报警门（OR）

| 项 | corridor_ds | corridor_coll_ttc | corridor_required_decel | crossing_coll_ttc | crossing_required_decel | overlap_coll_ttc |
|---|---|---|---|---|---|---|
| 目标 | VRU | VRU | VRU | VRU | VRU | VRU |
| 区域 | 行驶区 `front_driving_area` | 行驶区 `front_driving_area` | 行驶区 `front_driving_area` | 横穿 `left/right_crossing_area` | 横穿 `left/right_crossing_area` | 非走廊 ∧ 非横穿 |
| 接触 | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 若有碰撞：非 L/R/REAR* | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR 或 L/R | 须有碰撞：FRONT/FL/FR |
| 碰撞 TTC | | TTC < 3.5 | 不要求 | TTC < 3.5 | **须** TTC < 3.5 | TTC < 3.5 |
| 航向 | | | | **无**航向窗 | | |
| 近距 / 减速度 | gap < d_s ∧ 横向重叠 | | `a_req ≥ 3.0` ∧ 横向门 | | `a_req ≥ 3.0` ∧ 横向门 | |
| gate | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

### 2.2 定级 + 拉开豁免

定级三臂同前车（`imminent_ttc=2.0`，`side_upgrade_max_ttc=2.5`，`hard_brake_decel=3.0`）。`proximity_upgrade_exempt=true` 时 **gap_hit / decel_hit 关闭**，`ttc_hit` 仍可 IMM。

| 项 | 拉开豁免进入 | 保持 / 退出 |
|---|---|---|
| 开关 | `opening_exempt_min_rel_speed_mps=4.0`（≤0 关） | |
| 自车速 | 纵向车速 < `opening_exempt_max_ego_speed_kph=20` | 同左 |
| 相对纵开 | `v_obs−v_ego` > 4.0 m/s | 已豁免则 ≤ `exit=3.0` m/s 才退出（滞回） |
| 目标加速度 | 须有效，且纵加 > −`max_target_decel=1.0`（不能急刹） | 同左 |
| 间隙 | `gap > max(min_gap=1.3, 自车停车距 − 目标刹停距)`；自车停车用 `response_time`+`inside_safety_dist_min_decel=3.0`；目标刹停用 `obs_max_decel=6.0`（≤0 则目标瞬停） | 同左 |
| 对定级影响 | 只挡 gap / decel 升 IMM | TTC ≤ 2.0 仍可 IMM |

### 2.3 关键参数一览

| 键 | 现网 | vs 前车 |
|---|---|---|
| `ttc_sec` / `imminent_ttc_sec` | 3.5 / 2.0 | 同 |
| `hard_brake_decel_mps2` | 3.0 | 同 |
| `hard_brake_distance_m` | **25** | 前车 60 |
| `side_upgrade_max_ttc_sec` | 2.5 | 同 |
| 横穿航向窗 | **无** | 前车有 |
| `consecutive_frames` | 2（单计） | 前车 WARN/IMM 分计 |
| `opening_exempt_*` | 见上表 | 前车无 |

---

## 3. 前方盲区

1. 自车速有效区间约 [0, 15] kph；≥15 kph 不报，交给前碰。
2. 只认 VRU。
3. 须在 `front_blind_area`，且 `is_debug` 为 1（主功能）或 2（被过滤）。
4. 两路：停留（连续约 2 帧）或消失（上一帧 debug=1 在盲区、本帧该 id 从处理列表消失 → 当帧可报；仅走出盲区不算）。
5. 同目标本帧已有前碰证据（前车 / 前 VRU / 编队前车）时：不抢 HMI、不写账本。
6. 等级固定 WARNING。

---

## 4. 编队前车 / 领航碰撞（`PLATOON_LEAD_FCW`）

入口在 `PlatoonSafetyTask`：从 lead topic 建 `is_platoon_lead` 代理障碍，走与前车相同的 `AssessFrontVehicleRisk` + `GradeTtcAndDecelProximity`；HMI **OR** 进 `front_veh_collision_warn` / `front_warn`（不清除本帧前车已亮灯）。

### 4.1 选车与前置门（在报警门之前）

| 项 | 现网口径 |
|---|---|
| 总开关 | `platoon.enabled=true` |
| 自车速 | > 0.2 m/s（在评估后仍检查；不达标 Reset） |
| IPTS / follow_id | `require_follow_ipts_mode=false`：**不强制** IPTS∈{2,3} 与 id 精确匹配；无匹配 id 且仅 1 个 lead 时可单车兜底 |
| lead 新鲜度 | lead topic 须在 `world_model.topic_timeout_sec` 内 |
| 同向 | 先过航向差 ≤ `same_direction_heading_deg=60°`，否则 `miss=not_same_dir` |
| 间隙 | `ResolveLeadGap`：前杠→领航后杠；解析失败则整帧不报 |
| 代理障碍 | 写入 processed（去掉旧 platoon_lead），共用预测碰撞 / 区域图；无区域图时用「前方 ∧ 当前横向重叠」兜底走廊 |

### 4.2 报警门 / 定级（同前车骨架，参数来自 platoon.*）

`LeadRiskConfig` 把 platoon 参数灌进前车 config 再调 `AssessFrontVehicleRisk`。gate 名与前车相同。

| 项 | 领航现网 | vs 普通前车 |
|---|---|---|
| 报警 TTC `warning_ttc_sec` / `ttc_sec` | **2.5** | 前车 3.5 |
| IMM TTC `imminent_ttc_sec` | 2.0 | 同 |
| `hard_brake_decel_mps2` | 3.0 | 同 |
| `hard_brake_distance_m` | **40** | 前车 60 |
| `d_s` | 表值 **−0.5 m**（`is_platoon_lead`） | 普通障碍用原表 |
| 横穿航向窗 | 继承前车 conf（15°–165°），但领航通常走廊/同向 | |
| `side_upgrade_max_ttc` | 继承前车 2.5 | |
| `required_decel_use_current_lateral_overlap` | 强制 false | |
| 连续帧 | 2（**单计**，无 IMM 独立 confirmation） | 前车 WARN/IMM 分计 |
| 目标加速度 | 领航用有效上游加速度参与 lon_ca / 定级 | 感知障碍走自身滤波 |
| tracking_times Cap | **不限**（独立编队领航） | 普通障碍 tracking 不够最高 WARNING |

### 4.3 报警门对照（与前车同列）

| 项 | corridor_ds | corridor_coll_ttc | corridor_required_decel | crossing_coll_ttc | crossing_required_decel | overlap_coll_ttc |
|---|---|---|---|---|---|---|
| 条件骨架 | 同前车 | TTC < **2.5** | 同前车 | TTC < **2.5** | 同前车 ∧ TTC < **2.5** | TTC < **2.5** |
| 近距 / 减速度 | gap < **领航 d_s**（表−0.5） | | `a_req ≥ 3.0` | | `a_req ≥ 3.0` | |
| 远界 | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） | 领航不能挡自己（`designated_lead` 时 lead_ok 恒真） |
| gate | `corridor_ds` | `corridor_coll_ttc` | `corridor_required_decel` | `crossing_coll_ttc` | `crossing_required_decel` | `overlap_coll_ttc` |

定级三臂：`ttc_hit`（≤2.0） / `gap_hit`（领航 d_s） / `decel_hit`（≥3.0），与前车相同公式。

### 4.4 观察员紧急确认（编队段）

| 项 | 现网 |
|---|---|
| `observer_emergency_confirm_enabled` | **false**（默认关） |
| 确认源 OR | 自车双闪上升沿；或 lead `leader_veh_safe_stop_req` 上升沿 |
| Hold / 升档 | WARNING 进 Hold TTL≈1.5 s；上升沿且 Hold 非空 → 写 IMM 约 3 帧 |
| 细节 | 见文末「观察员紧急确认」；开启后仍受各风险 `upgrade_enabled` 回钳 |

### 4.5 三路横向对比（速查）

| 项 | 前车 | 前 VRU | 领航 |
|---|---|---|---|
| 目标 | 车辆（非逆行） | VRU | lead topic 代理 |
| 报警 TTC | 3.5 | 3.5 | **2.5** |
| IMM TTC | 2.0 | 2.0 | 2.0 |
| hard_brake 距离兜底 | 60 | **25** | **40** |
| d_s | 原表 | 原表 | 表 **−0.5** |
| 横穿航向 | (15°,165°) | 无 | 继承前车窗 |
| 拉开豁免 | 无 | 有 | 无 |
| 连续确认 | WARN/IMM **分计** | 单计 | 单计 |
| tracking Cap | 有 | 有 | **无** |
| HMI | front_veh + front_warn | front_vru + front_warn | OR 进 front_veh + front_warn |
| RiskType | FRONT_VEHICLE | FRONT_VRU | PLATOON_LEAD_FCW |

---

# 二、侧向类

## 5. 侧向挤压

怎么判（多路 OR，满足一路就可，再过连续帧）：

1. 总门：开关开、自车速 > 0.2 m/s。
2. 横穿滤除（仅挡 C–E）：航向差落在约 (45°, 135°) 开区间 → 关运动路径。同向/对向仍可走 C–E。
3. 纵向拉开跳过（仅挡 C–E）：车头/车尾间隙张开速度 > 约 0.5 m/s 且不是并排重叠 → 关运动路径。
4. WARNING 净空（D-WARN）：ContourGap ∈ [0, warning_gap_m=0.7]（可含前向走廊）；须高危带；横向远离速度约 ≤ 1.0 m/s。未过 IMM 后杠时即使 gap≤0.50 也可只落 WARNING。
5. WARNING 横向 TTC（C）：宽侧带 + 逼近（横向闭合 ≥ 约 0.35 m/s）前提下，`ttc_lat = (gap − 0.1 m) / v_close`，约 ≤ 3.0 s；默认 Frenet `SL_l_dot`；静止横向速度按 0。
6. 同向内收航向：C 路还要求车头内收约 ≥ 4°（已在 WARN 占用带可免）；D occupancy 不看航向。
7. IMMINENT 净空（D-IMM）：只比**车身** ContourGap ∈ [0, 有效 `imminent_gap`]；有效值按自车速查表（现网 0/5/15/30 kph → 0.40/0.40/0.45/0.50 m，空表回退标量 0.50）；cut-out 时再与 `cutout_side_coll_confirm_gap_m=0.30` 取 min；须 `past_imm_rear`；不含前向走廊；不要求横向逼近。
8. 侧碰升急（E）：须高危带 + 侧碰接触 + `past_imm_rear` + ContourGap 确认 + SideGapM < 约 1.5 m；然后 **OR**：① 动态碰撞 TTC 严格小于 `SideCollisionTtcLimit`（基线约 0.8；未过前杠约 0.6；弱内收约 0.5；front_driving 可放到约 2.0）；② FRENET `l_dot` 朝自车 ≥ 约 0.7 且碰撞 TTC < 约 2.0（拟合臂，可不看车身朝向门）。ContourGap 确认：cut-out **始终**要求；非 cut-out 时仅当自车速 ≤ `path_e_body_confirm_max_speed_kph`（现网 10 kph）也要求，确认上限=有效 imminent_gap。
9. Cut-out：纵重叠 + 自车更快 ≥ 约 2.0 m/s + 目标横移 ≤ 约 0.4 m/s → D-IMM 占用上限与 E 的 ContourGap 确认收到约 0.30 m；退出后按 ID 滞回约 0.4 s。
10. 宽侧带久留（A）：同 ID 在**宽侧带**且 ContourGap ∈ [0, presence_max_gap_m=1.5]（与 D-WARN 同 `CurrentOverlapGap`，可含前向走廊），墙钟**严格大于** 10 s（`now−first > high_risk_dwell_sec`）→ WARNING。
11. 转向灯/意图（B）：**宽侧带** + ContourGap 同上 + 对应侧转向意图 → WARNING。
12. IMM 后杠：默认比「目标前端 > 牵引车后杠」；规划路径有横向偏移时扩到「> 自车最后端（含挂）」。
13. 侧碰接触面仅 L/R/FL/FR（不含 RL/RR）；分级结果直接入账，不再二次压 IMM。
14. 连续确认约 2 帧。

### 各等级触发条件

| 项 | A dwell | B signal | C soft TTC | D-WARN gap | D-IMM gap | E 侧碰 |
|---|---|---|---|---|---|---|
| severity | WARNING | WARNING | WARNING | WARNING | IMMINENT | IMMINENT |
| 横穿/纵拉否决 | | | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s |
| 区域 | 宽侧带 | 宽侧带 | 宽侧带 | 高危带 | 高危带 | 高危带 |
| 纵向 | | | | | 默认：目标前端 > 牵引车后杠；<br>路径有横移时：> 自车最后端（含挂） | 默认：目标前端 > 牵引车后杠；<br>路径有横移时：> 自车最后端（含挂） |
| 间隙 | ContourGap ∈ [0, presence_max_gap_m=1.5] | ContourGap ∈ [0, presence_max_gap_m=1.5] | | ContourGap ∈ [0, warning_gap_m=0.7]；<br>可含同宽前向走廊 high_risk_front_extend_m（现网 7 m） | 只比车身 ContourGap ∈ [0, 有效 imminent_gap]（车速表 0.40–0.50）；不含前向走廊 | SideGapM < fit_closing_max_gap_m=1.5 |
| TTC | | | ttc_lat ≤ 3.0<br>（(gap−0.1)/v_close；Frenet SL_l_dot）；<br>静止目标横向速度按 0 | | | **OR**：① 动态 `SideCollisionTtcLimit`（基线 0.8；未过前杠 0.6；弱内收 0.5；front_driving 可放到 2.0）<br>② FRENET `l_dot` 朝自车 ≥ 0.7 且碰撞 TTC < 2.0 |
| 横向运动 | | | 逼近 ≥ 0.35 | 远离 ≤ 1.0 | | ① 动态臂不要求；<br>② 拟合臂要 `l_dot`≥0.7 |
| 内收角 | | | ≥ 4°（车体+速度）；对向另有左右窗；已在 WARN 占用带则免 | | | |
| Cut-out / 低速确认 | | | | | 纵重叠 + 自车更快 ≥2.0 + 目标横移 ≤0.4 → IMM 占用上限改 0.30 | cut-out 始终 ContourGap 确认；非 cut-out 且 ≤10 kph 也确认（上限=有效 imminent_gap） |
| Cut-out 效果 | | | | | IMM 占用上限 → min(查表, 0.30)（只比车身 ContourGap） | 侧碰 IMM 额外要求车身 ContourGap ≤ 确认上限；SideGapM / 碰撞 TTC 不变 |
| gate | hr_dwell | signal_hr | ttc_lat | warning_gap | imminent_gap | `imminent_coll` / `fit_coll` / `driving_coll` |

Cut-out 判定：三条件同时：① 纵重叠 `ego_front > obs_rear` 且 `obs_front > ego_front`；② `v_ego − v_obs ≥ 2.0` m/s；③ `|v_lat_obs| ≤ 0.4` m/s。

Cut-out 退出滞回：原始条件刚断后，按障碍 ID 仍按 cut-out 加严 `cutout_exit_hold_sec`（现网 0.4 s），避免 ContourGap 仍在 [0.30, 0.50] 时 D-IMM 一帧弹回。≤0 关闭。

## 6. 侧向 VRU

1. 自车速 > 0.2 m/s；只认 VRU。入口：左/右**高风险带**（不在带内不报；软净空/侧碰本身不单独开侧）。
2. 在带内即 WARNING。
3. IMMINENT（现网 `upgrade_enabled=true`）：净空约 ≤ 0.50 m（`imminent_gap`，不要求横向逼近），或侧碰 CollisionInfo TTC 约 ≤ 1.0 s 且接触区为 L/R/FL/FR（`coll`，不含 RL/RR）。关掉 upgrade 则只留 WARNING。
4. 目标整体越过车头（或落后车尾）且纵向间隙张开 > 约 2.0 m/s → 最高 WARNING；并排不限级。
5. 连续约 2 帧。不与前向 VRU 互灭灯。

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN |
|---|---|---|---|
| 区域 | 高危带 | 高危带 | 高危带 |
| 接触 | 要：该目标有侧碰，接触区为 L/R/FL/FR | 不要求 | 不要求 |
| 间隙 | 不要求 | VruSideGapM ≤ 0.50 m<br>\|SL_l\| − 半车宽 − 目标宽/2；<br>在 ego_body_area 记 0； | 不要求 |
| TTC | 碰撞 TTC ≤ 1.0 s | 不要求 | 不要求 |
| 纵向远离 | 整体越过车头或落后车尾，<br>且间隙张开 > 2.0 m/s → 压回 WARN | 同左 | 不要求 |
| HMI / 账本 | side_vru_warn + 命中侧灯；<br>SIDE_VRU；禁该侧；IMM 可开盒 | 同左 | 同左 |
| gate 标签 | coll | imminent_gap | high_risk<br>纵向远离压回时 lon_depart |

---

# 三、后方 / 逆行

## 7. 后方快速来车

1. 自车速 > 0.2 m/s（静止不报）。
2. 目标：车辆或骑行者（行人/手推车不报）。丢弃仅雷达/未置位 fusion（`fusion_state==2` 或 0）。
3. 须在后方区；同向航向差约 ≤ 60°。
4. 偏离意图（按位，当前 mask=7：转向灯 \| 领航变道 \| 路径横偏；压线 bit 默认未开）AND 间隙 TTC 约 < 3.0 s（恒速 `gap/vel_x_rel`，不用相对加速度；接近速度须 ≥ 约 0.5 m/s）→ WARNING 前提。目标侧须等于本帧偏离侧。
5. 升急（`upgrade_enabled`，现网默认 false）：开启且 CollisionInfo 有碰撞且 TTC ≤ 约 2.0 s（`imminent_ttc_coll_sec`）→ IMMINENT；关闭则固定 WARNING。关闭时观察员按键抬高也会被压回 WARNING（侧向禁轴保留）。
6. 连续约 2 帧。
7. 同 id 有本通道时，可关掉侧向挤压灯（账本保留）。

| 项 | WARN | IMM |
|---|---|---|
| 区域 | `ego_rear_area` | 同左 |
| 同向 | 航向差 ≤ 60° | 同左 |
| 偏离意图 | 须先有侧（mask=7：signal \| lead \| path）；目标侧 = 偏离侧 | 同左 |
| 接近 | `vel_x_rel` ≥ 0.5 m/s | 同左 |
| 间隙 TTC | `gap / vel_x_rel` < 3.0 s（恒速；`gap`=主动后杠→目标前端） | 同左 |
| 碰撞 TTC | 不要求 | 有碰撞且 TTC ≤ 2.0 s（`imminent_ttc_coll_sec`） |
| 升档开关 | | 须 `upgrade_enabled=true` |
| gate 标签 | gap_ttc | coll_ttc |

## 8. 逆行车辆（对向来车）

1. 自车速 > 0.2 m/s；只认车辆。
2. 目标航向差约 ≥ 150°，目标车速约 ≥ 1.0 m/s。
3. WARNING 区域/碰撞点：`front_driving_area` **或** 车头碰 FRONT / FL / FR；碰撞 TTC（车身重叠）&lt; 3.0 s。过速度门后一律要拦，不因 `is_static` 跳过。
4. IMMINENT 额外门（全部 AND，再 OR Grade）：`upgrade_enabled` ∧ **必须** `front_driving_area`（仅 FRONT/FL/FR、不在前方行驶区 → 最高 WARNING）∧ **当前碰撞覆盖度**（自车预测轨迹在 `collision.ttc_sec` 处的后轴位姿 × 目标**当前**框的横向重叠）`/ (2·ego_half_width) ≥ min_imminent_overlap_ratio`（现网 0.20；无时序预测轨迹 / 几何无效 → 门失败）∧ Grade（`a_req ≥ 3.0` **或** 可靠碰撞 TTC ≤ 2.5，对向用 `risk.oncoming_imminent_ttc_sec`）。无 `soft_near` / `hard_brake_distance`；无目标车速升档上沿；**不用** `future_lateral_overlap_m`。
5. 前向车辆会主动跳过已构成逆行的目标。
6. 连续约 2 帧。

| 项 | WARNING | IMMINENT |
|---|---|---|
| 区域 | 前方行驶区 | **必须**前方行驶区 |
| 碰撞点 | 在区域上 **再或** FRONT/FL/FR | 不设立（不额外卡接触区） |
| 碰撞覆盖度 | 无要求 | ≥20%（自车预测轨迹@ttc × 目标当前框 横向重叠 / 自车宽） |
| 目标速度 | ≥ 1.0 m/s | ≥ 1.0 m/s |
| 对向航向差 | ≥ 150° | ≥ 150° |
| 升档开关 | | 须 `upgrade_enabled=true` |
| 定级 | 碰撞 TTC &lt; 3.0 s | Grade：`a_req ≥ 3.0` **或** 重叠 TTC ≤ 2.5 s |
| gate 标签 | wrong_way_coll | wrong_way_coll |

---

## 观察员紧急确认（Risk 阶段，可选）

1. 开关：`platoon_safety.observer_emergency_confirm_enabled`（编队段现网默认关；独立打开时生效）。
2. 确认源（OR）：自车双闪上升沿，或领航 `leader_veh_safe_stop_req` 上升沿。
3. 行为：白名单 WARNING 先进 Hold（约 1.5 s TTL）；上升沿且 Hold 非空 → 写 Hold↑IMMINENT 约 3 帧。
4. **障碍物目标否决**（对齐旧 Cap 的后碰/远后距，仅挡按键升急，不改分类 Grade）：
   - 接触区为 `REAR` / `REAR_LEFT` / `REAR_RIGHT` → 不进 Hold、不写 IMM；
   - 或目标中心 `x` 在主动后杠后方超过约 10 m → 同上；
   - `EGO_*`、OCC、解析不到障碍物的证据不受本闸影响。
5. 另有各风险自己的 `upgrade_enabled`：关闭时 Observer 抬高的 IMM 仍会被压回 WARNING（如现网 `rear_fast`、可选 `side_vru` / 逆行等）。

---

# 四、规划 / 车道类

## 9. 画龙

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

## 10. 压线

1. 自车速 > 约 1.0 m/s。
2. 跟车模式（`TRAJECTORY_FOLLOW` / ipts=2）不判。
3. 相对车道线，边界裕量当前约 0.0 m。
4. 连续压线约 ≥ 2.0 s，或在约 5 s 窗口内累计压线约 ≥ 3.0 s → 报。
5. 采样 \|x\| 上限约 2 m，车道 \|l\| 上限约 5 m。

## 11. 急打转向

1. 自车速 > 约 1.0 m/s；确认时长约 0.2 s。
2. 转速支路：\|手轮角速度\| 超车速查表上限（低速约封 200°/s，更高车速逐步降到约 60°/s）。急弯时转速门限可再乘 κ 系数（最高约 1.5）。
3. 残差支路（有前馈时才比转角）：\|手轮 − atan(L·κ)·转向比\| 超车速查表上限；前馈 κ 用约 1.0 s 前瞻峰 \|κ\|。没有前馈时不比 \|手轮\| 残差，只看转速。急弯残差系数最高约 1.3。相对主控限幅还有约 1.15 裕量，贴边跟踪不报。
4. 画龙急弯抑制打开时，急打也会被抑制。
5. 安全横向输出有效时刷新抑制；释放后还继续抑制约 2 s（`safety_steering_suppress_hold_sec`）。

## 12. 驶离道路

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

## 13. 轨迹合法性

1. A 输入：规划 topic 超时约 1.0 s，或无 message / 无 behavior。仅 `HNP_CONTROL`；进入后约有 3 s 宽限；宽限后连续约 2 帧才亮。
2. B 几何：有 planning behavior 才评。点数至少约 2；点非有限，或时间/弧长非单调（允许很小的负增量门槛）→ 当帧报。
3. C 编队跟随（开着）：仅编队跟随 mode=2；采样弧长约 5～40 m 内，规划相对领航参考线横向偏移约 > 1.75 m，连续约 2 帧。
   - 有偏离侧意图（默认只认信号\|领航，mask=3，不含 path/lane）时可抑制；意图消失后还继续抑制约 2 s。
   - 安全横向打方向有效时抑制；释放后还继续约 2 s。
4. 总开关关则整类不报、不写 `EGO_TRAJECTORY_SANITY`。固定 WARNING。

---

# 五、动力学类

## 14. 湿滑路面

1. 开关开；底盘速度有效。
2. 自车速须严格高于约 20 kph（5.555556 m/s）。更低直接 skip，并清零四角滑移计数——避免低速急弯外侧轮速差误报。
3. 每角：`slip = (车速_kph − 该轮速_kph) / 车速_kph`。
4. \|slip\| > 约 20% 时该角计数 +1，否则清零；任一角计数 > 约 5 帧 → 报 `SLIPPERY_ROAD`。
5. 雨刮增益（不单独亮灯）：雨刮状态码匹配高速雨刮，并持续约 ≥ 30 s 后，滑移门限收到约 10%，帧数门限仍约 5。雨刮本身不会单独触发湿滑灯。

## 15. 侧翻风险

1. 开关开；定位有效，横向加速度有效。
2. 质量优先用控制估算（夹在约 1.1～5 万 kg），没有再用 EBS；都没有则用空载质心高度兜底。
3. 质心高度按质量在空载约 1.878 m 与满载约 2.08 m 之间线性插值（质量锚点约 2 万～4.8 万 kg）。
4. `LTR = 2·ay·h / (轮距·g)`；轮距约 1.97 m，g 约 9.8。\|LTR\| > 约 0.4 才算超限（空载大约等价 \|ay\| ≳ 2.1 m/s²）。
5. 还要运动学门：车速绝对值 > 约 1.0 m/s，且 \|横摆角速度\| ≥ 约 0.05 rad/s（压掉直线 IMU 尖峰）。
6. 上述 raw_hit 连续约 2 帧才报 `VEHICLE_ROLLOVER`；中间断了就清零重来。

## 16. 漂移风险

1. 开关开；定位和底盘有效；转向角有效；轴距/转向比有效。
2. 车速 > 约 15 kph。
3. \|横向加速度\| > 约 4.0 m/s²（压变道/匝道误报）。
4. 若转向角速度有效，则 \|转向角速度\| 须 ≤ 约 2.0 rad/s；打方向太猛的帧本帧不计窗。
5. 用自行车模型（含不足转向系数约 0.04）由车速+手轮角算 `yaw_ref`；`yaw_err = yaw − yaw_ref`。
6. 要同时满足：\|yaw_err\| > 约 0.6 rad/s，且不是「同号且 \|yaw\| < \|yaw_ref\|」的不足转向形态。
7. 以上 raw_hit 连续累计约 > 1.5 s 才报 `VEHICLE_DRIFTING`；中间断了清零。

## 17. 制动力不足

### A. 刹不住跟踪

1. 自车速 > 约 1.0 m/s。
2. 有明确制动请求：取控制/SG 更急（更负）的减速度指令；`a_cmd ≤ 约 -0.8 m/s²` 才进跟踪窗。
3. 启动宽限：制动意图上升沿后约 0.3 s（`braking_tracking_grace_sec`）内不累计误差；≤0 可关。宽限结束后再比数值。
4. 拿 `a_cmd` 和定位纵向 `a_meas` 比：若 `a_meas > a_cmd + 约 0.5`（实际比请求弱超过 0.5），开始累计；持续约 > 0.8 s（`braking_tracking_hold_sec`）就报。

### B. EBS 失效

1. 底盘 `ebs_fault` 为真，当帧就报（不看车速、不看持续窗）。

### C. 质量差

1. 自车速 > 约 1.0 m/s；控制质量和 EBS 质量都须为非零；控制质量会夹紧到约 1.1～5 万 kg。
2. 只在「控制估算质量比 EBS 更重太多」时报：`(control − ebs) / control > 约 30%`。EBS 偏重不报。任一侧质量为 0 不判。
3. 该比值超限须持续约 > 10 s 才报。
4. 启动后质量估计先暖机约 300 s（约 5 分钟），暖机期内 C 不报。
5. 报过一次后约 300 s（约 5 分钟）内不重复报；到期若仍超限可再报。

---

# HNP / 编队跟随门禁

底盘 `VehicleBodyInfo.hnp_work_status`，枚举与 `pnc::HNPStatus::Status` 相同：0 OFF、1 REJECT、2 READY、3 CONTROL、4 MRM_1、5 MRM_2、6 MRM_3、7 FAILURE。

`IsHnpControl`：字段存在且等于 3。`IsHnpStatusReady`：不是 0 / 1 / 2 / 7，即 3 以及 4 / 5 / 6。字段缺失两者都为假。

| 位置 | 判据 | 成立 | 不成立 | 现网 |
|---|---|---|---|---|
| 运行门禁 `require_hnp_ready_to_run` | `IsHnpStatusReady` | 报警和控制都发 | 流水线照跑；压报警和控制，原因 `hnp_not_ready` | true |
| 制动力不足 | `IsHnpControl` | 可评 tracking / ebs_fault / mass_diff | 不评，`skip=non_hnp_control`；清累计与 hold | 开 |
| 画龙 Type A | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 可报 Type A | Clear heading/lat/corner 振荡器，Type A 不报（非 3 或宽限内）；Type B 幅值仍可报；Type C 随 corner Clear | 开 |
| 轨迹合理性 A 输入 | 平台 `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 宽限后连续缺帧才报 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace`，缺帧计数清零 | 开 |
| 轨迹合理性 B 几何 | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 有规划行为才查空轨迹 / 点数 / 非有限 / 时间与 s 单调 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace` | 开 |
| 轨迹合理性 C 跟车一致性 | 不看 HNP。`ipts_function_mode == 2`（编队跟随），且 follow id 有效、有领航参考线、规划点数 ≥ 2 | 比规划轨迹相对领航参考线的横向偏差 | `gate_skip` | 开；跟 HNP 无关 |
| 主动自车轨迹 | 底盘新鲜且 `hnp_work_status == 3`，并且可用规划点 ≥ 2 | 主动轨迹走规划路径 | 走车体运动外推（横摆角速度） | 开 |
| 横摆曲率混合 | 不看 HNP。`yaw_rate_kappa_blend_enable`；规划消息在且 `ipts_function_mode == 2`，领航历史点 ≥ 2 | κ 用领航历史 | 否则用本车道中心线；都没有则 `none` | **现网 false（关）**；跟 HNP 无关 |
| 预测处理 | `IsHnpControl` 且 `message_source` 为 1 或 2 | 领航目标不进 processed，留给编队通道 | 1 / 2 当社会障碍物进碰撞 | 开 |
| 预测转 OCC | `IsHnpControl` 且 `message_source` 为 1 或 2，且 `fusion_state` 为 8 或 10 | 领航目标不进 OCC 多边形 | 1 / 2 仍可进 OCC | 开 |
| 短跟踪升级封顶 | `IsHnpControl` 时 `message_source != 0` 也豁免；`is_platoon_lead` 始终豁免 | 短跟踪不把证据压回 WARNING | 社会目标跟踪次数不够则压回 WARNING | 开 |
| 压线 | 不看 HNP。底盘 `ipts_function_mode_req == 2`（TRAJ_FOLLOW） | `skip_crosslane_in_follow_mode` 为真则跳过压线 | 照常查压线 | 跳过开关 true |
| 出路沿·编队贴边 | 不看 HNP。`ipts_function_mode == 2`，车道几何通道胜出，规划有风险且同侧，跟踪误差可信，领航有效且在前，车速 ≤ 5 m/s，车头距 ≤ 20 m | 严重度封在 WARNING，ELKA 不能升级；HMI 仍报 | 不封顶 | `road_departure_leader_untrust_platoon_enabled = true` |
| 编队安全 | 不看 HNP。`require_follow_ipts_mode` 为真时还要 follow id，且 `ipts` 为 2（编队跟随）或 3（车辆跟随） | 才建领航目标并做编队安全 | 直接返回 | 该开关 false，现网不拿 IPTS 当入口 |
| 跟踪测试 | `tracking_test_use_planning_path` 且 `IsHnpStatusReady` | 跟踪任务跟着规划曲线算 | 不计算、不输出，原因 `hnp not ready` | 测试开关 false，量产不走 |
