# ClassifiedRiskTask 流水线

分类告警：读 `processed_prediction_obstacles` + 已填好的 `collision_info`，写 HMI 灯和 Ledger。本身没有状态机，是固定顺序的 11 个子 Task。改本文件后按条件表改代码，不要另造顺序、不要把编队 FCW 塞进来。

下游出手（`IDLE/ACTIVE`、`BRAKE_ONLY/SEARCH/HOLD`）见 [TrajectorySearchTask状态机.md](./TrajectorySearchTask状态机.md)。过滤/富化见 [PredictionObstacleProcessTask算法.md](./PredictionObstacleProcessTask算法.md)。

函数命名：
- 入口：`ClassifiedRiskTask::Execute` → `pipeline_.Run`
- 共享工具：`classified_alarm::*`（`classified_alarm_utils.h`）
- 升档：`GradeTtcAndDecelProximity`、`GradeMergeCutInSeverity`、各子 Task 内 `Grade*`
- 入账：`AppendClassifiedEvidence` / `AppendClassifiedEvidenceWithSeverity`，最后都过 `CapObstacleEvidenceSeverity`

`collision_info` 由同级 `PredictionObstacleCollisionTask` 先写（`CollisionRiskTask` 里预测碰撞 → OCC 碰撞 → **本 Task**）。分类告警不自己算车体重叠。

## 流水线

`RiskAssessmentTask` = `PlanningRiskTask` → `DynamicsMonitorTask` → `CollisionRiskTask` → `PlatoonSafetyTask`。`PlatoonSafetyTask` 共用 `GradeTtcAndDecelProximity`，**不是**本流水线的一步。

```mermaid
flowchart TD
  A[PredictionObstacleCollisionTask] --> B[OccCollisionTask]
  B --> C[ClassifiedRiskTask]
  C --> T1[FrontVehicle]
  T1 --> T2[FrontVru]
  T2 --> T3[FrontBlindZone]
  T3 --> T4[PotentialCutIn]
  T4 --> T5[SideSqueeze]
  T5 --> T6[SideMerging]
  T6 --> T7[SideVru]
  T7 --> T8[RearFast]
  T8 --> T9[MultipleVru]
  T9 --> T10[VruAbnormal]
  T10 --> T11[WrongWay]
```

`○` 是每个子 Task 共用的前置：`enabled`、自车速、processed 列表。边上的 `1:` `2:` 是同一源出边的判定顺序。

## 共享门

| ID | 作用 | 条件 | 当前值 |
|---|---|---|---|
| G0 | 子 Task 开关 | `classified_risk.<name>.enabled` | 见子表 |
| G1 | 自车速 | `ego.speed > min_ego_speed_mps`（盲区是 **上限** kph） | 0.2 m/s |
| G2 | 输入 | 只扫 `QueryProcessedPredictionObstacles()`，不扫原始 prediction / OCC | — |
| G3 | 连续帧 | `raw_hit` 连续 `consecutive_frames` 帧才点灯、才入账；miss 清零 | 默认 **2** |
| G-IMM | **≥ IMMINENT 封顶** | `is_debug_obstacle==1` **且** `fusion_state≠8` 才允许 IMMINENT；0/2 或 OCC-only(8) 一律压成 WARNING | `CapObstacleEvidenceSeverity` |
| G-LAT-REAR | 横向避让升级范围 | side_squeeze / side_merging / side_vru / potential_cut_in / rear_fast_approaching 的目标中心必须满足当前车体系 `x >= 整车尾部x - 10m`，否则最高 WARNING；挂车连接且模型启用时以挂车尾部为准 | `CapLateralObstacleEvidenceSeverity` |

`is_debug_obstacle`：0 保留、1 主功能、2 被过滤。G-IMM **不挡 WARNING**。`fusion_state` 位：1 fuod、2 radar、4 lod、**8 occ**、16 v2v、32 camera。

类型：
- `IsVehicle`：子类型是车，或 `type==VEHICLE`；VRU 子类型直接否
- `IsVru`：子类型行人/板车/摩托/三轮，或 type 行人/自行车，且 `FitsVruSize`（长≤3 m 宽≤2 m）；车型子类型否

TTC 两种，不要混：
- **车体重叠 TTC** = `collision_info.ttc_sec`（须 `has_collision`）
- **软 TTC** = `obstacle.ttc_sec`（Frenet 纵向）。前车 / 前 VRU / 逆行的 **命中** 只用重叠 TTC。

`ReqDecel`：正值所需减速度，与 TrajectorySearch 智能刹共用 `ComputeLonBrakeKinematics` 的 **`a_req`**。\(s_{\mathrm{brake}} = gap - d_s - 0.4 v_{\mathrm{rel}}\)，\(d_s\) 按相对速度查 `lon_brake.safety_dist_*`（配置 0–40 km/h → 3.0 m，60 → 4.0，80 → 4.5，**不是** RSS \(d_{\min}\)）。\(a_{\mathrm{req}} = (v_{\mathrm{rel}}^{2}/(2 s_{\mathrm{brake}}) - a_{\mathrm{lead}}) \times\) `lon_brake.decel_gain`（默认 1.2）。升档不夹 `[1, 4]`。gap 无效或 \(a_{\mathrm{req}}\le 0\) 则算不出 `req`。升 IMM 三个或：重叠 TTC `≤ imminent_ttc_sec`、`req ≥ hard_brake`、保险杠间隙 `gap ∈ [0, d_s)`（`d_s` 按**自车车速**查同一张表）。详见 [TrajectorySearchTask算法.md](./TrajectorySearchTask算法.md) §5.2。

## 升档函数

同一源有多档时，按下表序号判定（先真先定，后面不再升）。

### S-DECEL（`GradeTtcAndDecelProximity`）

调用：前车、前 VRU、逆行（编队 FCW 同函数，不在本 Task）。前车 `hard_brake=3` / `imminent_ttc=2.5` / `dist=60`；前 VRU `dist=25`；编队/逆行 `dist=40`。连续帧确认默认 2。

**当前横向重叠** `HasCurrentLateralOverlap`：\|`SL_l`\| ≤ 自车半宽 + `ego_geometry.collision_buffer_m` + 障碍物沿路径法向半宽 + 按类型的 `collision.{obstacle,truck,vru}_obstacle_buffer_m`（与碰撞检测同一套 buffer；编队兜底走廊同样带 buffer）。

**升档入口**（须先满足任一，否则直接 WARNING——即使 TTC≤2.5、`req` 很大也不升）：

| 入口 | 条件 |
|---|---|
| `inside_ds` | bumper gap `< d_s × imminent_safety_distance_ratio`，且当前横向重叠或已评估 FRONT_* 碰撞 |
| `collision` | 已评估 FRONT/FRONT_LEFT/FRONT_RIGHT 碰撞，且 TTC `< warning_ttc` |
| `soft_near` | 无 body 碰撞，软 TTC `< warning_ttc`，且 `SL_s`/`path_s` ≤ `hard_brake_distance_m`，且当前横向重叠 |
| `independent_decel` | 当前横向重叠，且 `req ≥ hard_brake` |

过入口后定级。同一帧取最高档。

**IMMINENT（满足任一）**

| # | 条件 |
|---|------|
| 1 | 车头碰撞（`FRONT` / `FRONT_LEFT` / `FRONT_RIGHT`），且碰撞 TTC ≤ **2.5 s**（对向用 `risk.oncoming_imminent_ttc_sec`） |
| 2 | 当前横向已与自车重叠，且 bumper 间隙 **< d_s** |
| 3 | 当前横向已与自车重叠，且所需减速度 **≥ 3 m/s²** |
| 4 | 已有车头碰撞（TTC < warning_ttc），且所需减速度 **≥ 3 m/s²** |
| 5 | 已有车头碰撞（TTC < warning_ttc），且 bumper 间隙 **< d_s** |

**WARNING（已命中报警入口，但不满足上表任一 IMM）**

| # | 条件 |
|---|------|
| 1 | 车头碰撞，TTC ∈ **(imminent_ttc, warning_ttc)**，间隙 ≥ `d_s`，所需减速度 < 3 m/s² |
| 2 | 走廊近距：无碰撞，间隙 ∈ **[0, 2) m**，但横向未重叠 |
| 3 | 横穿侧碰：接触仅为 `LEFT` / `RIGHT`，横向未重叠——即使 TTC 很短也锁 WARNING |
| 4 | 无车头碰撞、无横向重叠时的其它入口命中 |

**侧方目标 TTC 门限**（前车/前 VRU）：当前**无**横向重叠（含 buffer）的目标，上表的间隙（< d_s）与所需减速度（≥ 3 m/s²）判据只在碰撞 TTC ≤ `side_upgrade_max_ttc_sec`（默认 **2.5**，负数关闭）时生效；碰撞 TTC 判据（#1）不受影响。理由：侧方目标的 gap/`req` 按当前保险杠间距算，而真正接触还要走 `path_s`，会被夸大并随感知抖动跳变（L4-40917 519 帧骑行者、L4-41193 576 帧斜穿大车）。逆行、编队不设该门限。

conf / `lon_brake`：`response_time_sec=0.5`，`decel_gain=1.2`，`safety_dist_m=3/3/3/3/4/4.5`（对 0/10/20/40/60/80 km/h）。

TTC 取值：有重叠用 `collision_info.ttc_sec`，否则才用软 TTC。前车/前 VRU 的 `warning_ttc` 就是各自 `ttc_sec=3.5`；逆行 `3.0`；编队 `platoon.warning_ttc_sec=3.5`。

`req` = 未夹上限的 `a_req`：前车刹车且会在最近点前停下（含自车更慢、间距在拉开）时按两车刹停距离算，否则按响应后相对运动 `a_kin + b_lead`（公式见 TrajectorySearchTask算法 §5.2）。前车减速本身不再与 gap 无关地抬高 req。gap 用 `FrontHardBrakeGapM`（当前保险杠间距：`SL_s − 前杠 − 沿路径半长`；无 Frenet 用 `x − 半长 − 前杠`。不用未来重叠 `path_s`）。智能刹用同一个 `a_req` 再夹命令。

> **关键**：横穿 RIGHT/LEFT 接触且当前无横向重叠时，`collision`/`independent_decel`/`inside_ds` 均不成立 → **锁 WARNING**（`req` 仍可写入账本）。

### S-COLL（侧向碰撞 TTC）

调用：加塞/汇入 `GradeMergeCutInSeverity`。后向快近当前固定 WARNING（`imminent_ttc_coll=2.0` 保留，不升档）。

| 顺序 | 条件 | 结果 |
|---|---|---|
| 0 加塞/汇入 | 横向 TTC 不在 WARNING 带（`v_close≥min_lat` 且 `ttc_lat≤warning_ttc_lat`） | NONE（加塞还可 occupancy 补 WARNING） |
| 1 | 侧碰 `ttc_coll ≤ imminent_ttc_coll` | IMMINENT |
| — | 其余（已过 0） | WARNING |

### S-SQUEEZE / S-VRU-SIDE

挤压、侧 VRU：IMM 是 **侧碰 TTC 或间隙**（逼近仅 WARNING 软 TTC 需要；挤压另有 **fit_closing** 升 IMM），WARNING 另开。挤压 WARNING = 软横向 TTC **或** occupancy 间隙；侧 VRU WARNING = 已在高风险侧带。侧 VRU 当前 `upgrade_enabled=true`；越过车头/车尾且纵向间隙张开 > `min_lon_departing_mps` 时最高 WARNING。

## 子 Task 条件表

每个子 Task：G0/G1 miss → 清连续帧、不入账。G3 未满 → 灯灭、不入账（盲区 vanish 例外）。入账后再过 G-IMM。

| ID | Task / RiskType | 开 | 命中（raw_hit） | 升档 | HMI |
|---|---|---|---|---|---|
| T1 | `FrontVehicleCollisionAlarmTask` `FRONT_VEHICLE` | Y | `IsVehicle` 且（走廊 **或** 横穿 **或** 重叠 TTC **或** `inside_ds` **或** 独立 req）。走廊：`front_driving_area` 且非侧/后接触；近距 bumper `[0, 2.0m)` 仍须在走廊。横穿：左/右 crossing + 接触 FRONT_*/LEFT/RIGHT + TTC `<3.5` + 航向 `(15°,165°)` + lead_ok（TTC 外推）。重叠 hit = 不在走廊/横穿 + TTC `<3.5` + lead_ok，**排除** \|Δh\|≥**150°**（交给逆行）。`inside_ds` / 独立 req（走廊内+横向重叠+lead 近端面）亦可命中。纯后方/侧方起源跳过 | S-DECEL（入口+OR）；`hard_brake=3` `imminent_ttc=2.5` `dist=60` `consec=2` | `front_veh_collision_warn` + `front_warn` |
| T2 | `FrontVruCollisionAlarmTask` `FRONT_VRU` | Y | 同 T1 命中/lead，但 `IsVru`；横穿**无**航向门；overlap **不**排除对向 | S-DECEL；`hard_brake=3` `imminent_ttc=2.5` `dist=25` `consec=2` | `front_vru_collision_warn` + `front_warn` |
| T3 | `FrontBlindZoneAlarmTask` `FRONT_BLIND_ZONE` | Y | 自车速 `[0, 15) kph`。stay：盲区里 debug=1 **或** 2。vanish：上一帧 debug=1 在盲区、本帧 id 消失（无连续帧）。同 id 本帧已有前车/前 VRU 证据则 suppress | 固定 WARNING（`ClassifiedActionSeverity`） | `front_blind_zone_warn` + `front_warn` |
| T4 | `PotentialCutInAlarmTask` `POTENTIAL_CUT_IN` | **N** | 默认关。开时：`IsVehicle` 且只在 `left/right_front_cut_in_area`（**不是** `front_driving_area`）。S-COLL 非 NONE，或 occupancy `0≤gap≤warning_gap`。TTC 路径还要到达窗：`s + vel_x_rel·ttc_lat` 落在保险杠 + `v_ego·warning_arrival_thw` 内 | S-COLL：`warning_ttc_lat=3` `imm_coll=2`；occupancy 只 WARNING | `potential_cut_in_warn`；方向 LEFT/RIGHT |
| T5 | `SideSqueezeAlarmTask` `SIDE_SQUEEZE` | Y | `IsVehicle` 且（`ego_left/right_area` **或** 高危侧带）。过航向交叉带、纵向远离、内收角等否决。同 ID 与 cut-in/前车/后车灯优先级见流水线后 `SuppressSameIdClassifiedHmiAlarms`。occupancy 另要高风险侧带 | S-SQUEEZE：侧碰 TTC `<0.8`（未过前杠 `<0.6`）或切片间隙 `≤0.50`；历史拟合靠近 IMM：侧碰 TTC `<2s`、间隙 `<1.5m`、Frenet 拟合有效且拟合 `l_dot` 朝自车 `≥0.4m/s` 连续 **2** 帧（不看航向门，可旁路普通确认，conf `fit_closing_*`）；WARNING = 软 TTC≤3 **或** 间隙≤0.70 且慢离 | `side_squeeze_warn` |
| T6 | `SideMergingAlarmTask` `SIDE_MERGING` | **N** | 默认关。开时：ramp APPROACH/ON，`IsVehicle` 侧区，S-COLL≠NONE。同 id T4 suppress | S-COLL（IMM ≤`imminent_ttc_coll`） | `side_merging_warn`。IMMINENT 可进入动作层 C8 |
| T7 | `SideVruAlarmTask` `SIDE_VRU` | Y | `IsVru` 且 `ego_*_high_risk_area` | 当前 `upgrade_enabled=true`：侧碰 TTC≤2.0 或间隙≤0.50 → IMM；目标整体越过车头（或落后车尾）且纵向间隙张开 > `min_lon_departing_mps`（**2.0**）时最高 WARNING（gate=`lon_depart`）；关升档则恒 WARNING | `side_vru_warn`。IMMINENT 可进入动作层 C8 |
| T8 | `RearFastApproachingAlarmTask` `REAR_FAST_APPROACH` | Y | 须先解析偏离侧（转向灯 / 头车变道 / 规划路径横偏 / 压线；conf `deviation_source_mask=7` = 前三源，**不含压线**）。`IsVehicle`、`ego_rear_area`、同向、`vel_x_rel≥min_closing`、后向间隙 TTC `<3.0s`、目标侧 = 偏离侧；`consecutive=2` | 固定 WARNING（`ttc_sec=3`；`imminent_ttc_coll=2.0` 保留） | `rear_fast_approach_veh_warn`；禁入偏离侧 |
| T9 | `MultipleVruAlarmTask` `MULTIPLE_VRU` | **N** | `InVruAlarmScope` 的 VRU 数 `≥ min_count`（2） | `ClassifiedActionSeverity`（TTC ≤1.5 → IMMINENT，再过 G-IMM） | `multiple_vru_warn` + `front_warn` |
| T10 | `VruAbnormalBehaviorAlarmTask` `VRU_ABNORMAL` | **N** | `IsVru` 且 scope 内：横向冲向自车 `≥ min_lat_speed` **或** 走廊内对向。同 id 已有前 VRU 则 skip | 同 T9 | `vru_abnormal_behavior_warn` |
| T11 | `WrongWayVehicleAlarmTask` `WRONG_WAY_VEHICLE` | Y | 默认开。`IsVehicle`、走廊或前碰、对向、`speed≥min_speed`、重叠 TTC `< ttc_sec`（动目标不因 `is_static` 免拦截） | S-DECEL：`ttc=3` `hard_brake=3` `imminent_ttc=2.5` `dist=40` | `wrong_way_veh_warn` |

`lead_ok`（T1/T2 走廊/横穿/重叠 TTC）：无头车则过；有头车则重叠点纵向 s 必须 ≤ 头车后端（未知拦截点失败）。`gap < d_s` 命中不走这道门。

T1 对每个目标独立做连续帧确认，并保留所有已确认的前车证据；代表目标仍按严重度优先、同级最小 TTC 选取。动作层分别计算各目标制动（包含速度优势限幅），再取最大强度，避免只保留代表目标而漏掉另一目标的更强制动需求。

前车/前 VRU bumper 间隙 = `FrontHardBrakeGapM`（`SL_s − 前杠 − 沿路径半长`）。`d_s` 升档按自车车速查表，与刹停公式里按 \(v_{\mathrm{rel}}\) 查表分开。

## 不做

- 不写 `GuardianOutput` 控制量，不选轨迹。
- 不改 `processed_prediction_obstacles`，不填 `collision_info`。
- 不用 OCC 多边形当分类目标（`fusion_state==8` 即使 debug=1 也不能 ≥ IMMINENT）。
- 分类任务只写证据；`SIDE_MERGING` / `SIDE_VRU` 的 IMMINENT+ 横向准入由动作层 C8 处理。
- `Reset()` 只清各子 Task 连续帧（经 `pipeline_.Reset()`）。

`frame==nullptr` 或 `output==nullptr` 时 `ClassifiedRiskTask::Execute` 返回 `false`。子 Task `frame==nullptr` 也 `false`；关开关 / 车速不够返回 `true`。

## 同 ID HMI 抑制（流水线后处理）

11 个子 Task 跑完后，`ClassifiedRiskTask::Execute` 调用 `SuppressSameIdClassifiedHmiAlarms`（`classified_alarm_utils.h`）：

- **只关 HMI 灯，不改 Ledger**。
- 优先级：`REAR_FAST_APPROACH` > `SIDE_SQUEEZE` > `POTENTIAL_CUT_IN` > `FRONT_VEHICLE` / `FRONT_VRU`（同 `target_id`）。
- 被更高优先级压掉的 cut-in / 前车 / 前 VRU 分类灯关掉后，若已无其它前方类灯（盲区 / 逆行 / 多 VRU / VRU 异常等），再清 `front_warn`。
- 侧向方位灯（left/right）仍由各子 Task 原样写出，本函数不改。

与任务内 suppress（如盲区被同 ID 前车/VRU 证据挡住、挤压被同 ID cut-in 关灯）并存：任务内可能不写证据或只关本类灯；本函数按整帧账本再做一次跨类灯优先级。

## 下游怎么用 Ledger

写完后 `RiskAssessmentTask` 可再跑 **观察员紧急确认**（`ObserverEmergencyConfirm`，见 `docs/safety_guardian/编队观察员紧急确认_设计说明.md`），再对每条 evidence `FillSuggestedAction`，然后 `alarm_hold`。

[TrajectorySearchTask状态机.md](./TrajectorySearchTask状态机.md) 读的是 **Ledger 封顶后的 severity**：

| 搜索条件 | 分类告警对应 |
|---|---|
| C1 `MaxSeverity ≥ IMMINENT` | 任一条过 G-IMM 的 IMMINENT（含前车 S-DECEL） |
| C4 低速前向或车头前方重重叠 | 低速分支要求 ≥IMMINENT 且方向 FRONT；重叠分支按目标当前车身几何和前杠前方位置检查，支持碰撞及近距证据（包括 SIDE_VRU），不依赖证据方向或避让路径 SL_l |
| C8 横向准入 | 明确 ≥IMMINENT 侧碰或 SIDE_SQUEEZE/SIDE_MERGING/SIDE_VRU；仅前向紧急风险须纯制动复核仍碰撞才允许首次横搜。既有横向避让按原续行逻辑处理。 |

顶栏 `risk.severity` 要等 `TrajectoryTrackingTask` 选出刹车/横向轨迹才从 NONE 跳到 IMMINENT。WARNING 只在 `risk_evidences` 和 HMI 灯上。

## 改代码对照

| 要改的行为 | 先改本文件 | 再改 |
|---|---|---|
| 子 Task 顺序 / 增删 | 流水线图 | `classified_risk_task.cc` `AddStep` |
| ≥ IMMINENT 谁能进 | G-IMM | `AllowsImminentObstacleEvidence` |
| 前车/前 VRU/逆行何时 IMM | S-DECEL + T1/T2/T11 | `GradeTtcAndDecelProximity`、对应 `*.cc`、conf |
| 加塞/汇入升档 | S-COLL + T4/T6 | `GradeMergeCutInSeverity` |
| 挤压升档 | S-SQUEEZE + T5 | `GradeSideSqueeze` + Execute 内 `fit_closing` |
| 连续帧 / 开关 / 阈值 | 子表当前值 | `safety_guardian.conf` `classified_risk.*` |
| 搜索何时刹车-only | 不改搜索图，只保证 Ledger 类型/方向 | 状态机 C4/C8 |

碰撞类 evidence 的普通确认默认连续 2 帧（OCC、各分类及编队）。动作层收到已确认的 IMMINENT 后当帧进入 ACTIVE；规划清除确认和停车保持释放规则沿用原逻辑。

前向车辆/VRU/逆行/编队的req分支独立命中：目标在front_driving_area（编队另有几何门）、未越过领航边界、当前横向车身重合且req达到本类IMMINENT门限时，不要求has_collision、碰撞TTC、2m近距或hard_brake_distance。领航边界比较的是目标当前近端面s与领航车当前车尾s；此分支不复用未来碰撞点的领航检查。普通命中仍按2帧确认。横穿/旁侧/后方入口及来源封顶沿用原逻辑。

领航车经数据适配后，与普通障碍车共用 `EvaluatePredictionObstacleCollision`（自车实测运动预测 + yaw-rate 双轨迹碰撞）和 `AssessFrontVehicleRisk`（碰撞、近距、安全距离、所需减速度入口及分级）。不再沿规划 v/t 单独做领航车碰撞采样。领航车本身不参与“被领航车遮挡”的边界否决；目标选择、同向约束、编队配置及 `PLATOON_LEAD_FCW` 身份保留。

领航车直接保留有效的 `LeadVehicle.accelerate()`，跳过普通障碍物的速度/加速度估计，并设置加速度有效标记。无效值（缺失、非有限、超出 [-10,5]）保持无效。领航车适配结果进入 processed obstacles，供制动路径、规划清空及停车保持复用；停车保持支持编队外部 ID。

领航车的有效安全余量为 `max(0, lon_brake.safety_dist_m 插值结果 - 0.5m)`，普通障碍仍使用原表。距离入口及距离分级按自车速度查询，所需减速度按相对速度查询，统一在共用 `LonBrakeSafetyDistM` 中扣减；当前低速配置下领航车为2.5m，给主功能3m停车目标留出0.5m间隔。碰撞TTC与前车制动等独立入口继续有效。
