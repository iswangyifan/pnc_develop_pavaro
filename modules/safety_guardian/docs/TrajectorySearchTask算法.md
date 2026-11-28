# TrajectorySearchTask 算法

每帧在 `SearchSpaceTask` 给出的 `lat_search_space` 上选一条横向逃逸（或仅刹车），写入 `ActionWorkspace.selected_trajectory`。本文件是该算法的依据：改搜索、叠刹、HOLD/BRAKE 分支时，先改本文件再改代码。

外层 `IDLE/ACTIVE` 与内层 `BRAKE_ONLY / SEARCH / HOLD` 的转移条件见 [TrajectorySearchTask状态机.md](./TrajectorySearchTask状态机.md)。本文件写**转移之后做什么**，不另造 Cn。

实现：

- 入口：`TrajectorySearchTask::Execute`（`tasks/action/trajectory_search_task.cc`）
- 外层状态：`UpdateSearchFsm`（`common/ego/planning_path_collision.cc`）
- 逃逸几何：`tasks/action/lateral_escape/`（`EvaluateLateralEscapeOptionWithDynamics`）
- followed 锁存：`CaptureFollowedEscapePath`（由 `TrajectoryTrackingTask` 在横跟成功后写入）
- 产出结构：`SelectedTrajectory`（`common/action/trajectory_response.h`）、`FollowedEscapePath`（`common/ego/escape_predicted_trajectory.h`）

`l > 0` 为左。横移 `direction = +1` 左，`-1` 右。

## 做什么 / 不做什么

做：

- 跑外层避让状态；`ACTIVE` 内按 C4…C8 走 BRAKE_ONLY / HOLD / SEARCH。
- SEARCH：在 `lat_search_space` 里按步长采样 `(direction, shift_m)`，取**第一条**几何+动力学可行的横移。某一侧横加超限后停掉该侧更大偏移，对侧继续。
- 必要时在逃逸几何上叠纵向智能刹，或纯沿自车预测路径刹。
- 写 `selected_trajectory` 与 mode/reason；不直接发 `GuardianOutput` 控制量（Tracking 负责）。

不做：

- 不算自由 `l`（那是 `SearchSpaceTask`）。
- 不按旧「五档开盒」（本车道/旁车道 allow_*、warning_only、primary 挂名选档）——现行代码已不用那套。
- 不做多候选打分；同偏移优先左（`direction` 降序）。
- 不跨帧改 `lat_search`；followed 由 Tracking 捕获，本 Task 只读。

流水线：`ResponseActionTask` = `SearchSpaceTask` → **`TrajectorySearchTask`** → `TrajectoryTrackingTask`。

## 总流程

```mermaid
flowchart TD
  A["清空 selected + escape debug"] --> B["UpdateSearchFsm"]
  B --> EK{"本帧道路偏离 IMM+ 且 ELKA/升级开关开启?"}
  EK -->|是| EP["stitch 起点 + Pursuit 0.2s 推演 3s"]
  EP --> EV{"复用搜索碰撞/动力学检查"}
  EV -->|通过| EO["接受 ELKA 候选，交 Tracking"]
  EV -->|失败| C{"C4 前向仅刹?"}
  EK -->|否且 IDLE| Z["reason=外层 reason 返回"]
  EK -->|否且 ACTIVE| C
  C -->|是| BR["BRAKE_ONLY 智能刹"]
  C -->|否| D{"横向动作准入 C8?"}
  D -->|否| BR2["BRAKE_ONLY / 无制动需求时等待"]
  D -->|是| E{"followed 可 HOLD? C5"}
  E -->|是| H["HOLD 填回 followed 可叠刹"]
  E -->|否| S["mode=SEARCH"]
  S --> F{"free_l / 时间轨迹 / samples"}
  F -->|失败且 followed 可填| H2["HOLD"]
  F -->|失败且 followed 不可填| BR3["BRAKE_ONLY C6"]
  F -->|有 samples| G["SearchFirstFeasibleLatSearch"]
  G -->|命中| OK["写 LATERAL_* selected"]
  G -->|全失败| F2{"followed 可填?"}
  F2 -->|是| H3["HOLD"]
  F2 -->|否| BR4["BRAKE_ONLY C6"]
```

## 常量与配置

| 量 | 来源 | 当前值 | 用途 |
|---|---|---|---|
| 横移采样步长 | 代码 `kLatSearchShiftStepM` | 0.2 m | `lat_search` 内离散偏移 |
| 搜索时预算 | 代码 `kSearchTimeBudgetMs` | 40 ms | 单帧横向评价截止 |
| 侧向仅刹下限 | 代码 `kMinLateralOnlyBrakeMps2` | 2.0 m/s² | 无前向 IMM+ 且 lat_search 不可用时的刹下限 |
| 低速前向仅刹 | `lateral_escape.low_speed_front_brake_only_kph` | 15 | C4 一支；`<0` 关闭 |
| 前向重合时仅刹车 | `lateral_escape.front_critical_overlap_brake_m` | 0.1 m | C4 一支；`<0` 关闭 |
| 未来前向重合时仅刹车 | `lateral_escape.future_front_overlap_brake_m` | 0.5 m | C4 一支；`<0` 独立关闭 |
| 规划清确认帧 | `lateral_escape.planning_clear_confirm_frames` | 3 | 外层 C2 |
| 规划路径即将碰撞 TTC | `lateral_escape.planning_collision_ttc_sec` | 4.0 s | C2 `PlanningPathHasImminentCollision` |
| 逃逸路径即将碰撞 TTC | 代码 `kDefaultImminentCollisionTtcSec` | 2.0 s | C5 `EscapePathHasImminentCollision` |
| 候选路径碰撞时域（运动） | `lateral_escape.candidate_collision_horizon_sec` | 2.0 s | SEARCH 评价 LTCP 候选对**运动**多边形；`<0` 时运动/静物都关闭时域帽 |
| 候选路径碰撞时域（静物） | 代码 `kCandidateStaticCollisionHorizonSec` | 3.0 s | SEARCH 对 `!has_velocity`（processed `is_static` / 静态 OCC）用 3 s；`<0` 的运动帽关闭时静物也不再单独加帽 |
| 搜索/LTCP 路程帽 | `lateral_escape.max_consider_path_s_m` | 40 m | 搜索轨迹与候选采样上限 |
| C2 规划路径 OCC | `lateral_escape.planning_path_occ_enabled` | conf **false** | false 时 C2 只查 prediction，不扫 OCC |
| C5 当前逃逸路径 OCC | `lateral_escape.current_escape_occ_enabled` | conf **false** | false 时 C5 只查 prediction，不扫 OCC |
| SEARCH 候选 OCC | `lateral_escape.search_candidate_occ_enabled` | conf **false** | false 时候选多边形不追加 OCC |
| OCC 风险任务 | `occ.collision_enabled` | **true** | 只关 `OccCollisionTask` 账本/灯，不影响上三处 |
| FreeSpace 静态 OCC | `freespace.occ_enabled` | **true** | 只关 FreeSpace 静态 OCC，本 Task 不读 |
| Stanley | `lateral_escape.stanley_controller_conf_file` | Tracking 用 | 本 Task 不读 |
| 目标 l 限速 | `lateral_escape.target_l_slew_mps` | 0.6 m/s | 触发证据 `severity` 不是 CRITICAL 时，`current_target_l` 向搜索 `target_l` 靠近的 `|dl/dt|`；`≤0` 则本帧贴到 `target_l`（旧行为） |
| CRITICAL 时目标 l 限速 | `lateral_escape.target_l_slew_escape_mps` | 1.5 m/s | 触发证据 `evidence.severity == CRITICAL` 时用这个；`≤0` 则仍用 `target_l_slew_mps` |
| 停稳余量 d_s 相对速度 | `lon_brake.safety_dist_speed_kph` | 0,10,20,40,60,80 km/h | 与 `safety_dist_m` 等长查表 |
| 停稳余量 d_s | `lon_brake.safety_dist_m` | **3.0 / 3.0 / 3.0 / 3.0 / 4.0 / 4.5** m（对 0–80 km/h） | 智能刹与 S-DECEL：`s_brake = gap − d_s − 反应阶段相对接近位移`；两端外取端点，中间线性插值 |
| 反应期制动计入上限 | `lon_brake.response_decel_credit_cap_mps2` | **4.0** m/s² | 当前−6按−4计入，−2不变，正加速度按0；仅影响需求公式，不限制输出；非正/非有限配置拒绝加载 |
| 反应延迟 | `lon_brake.response_time_sec` | **0.5** s | 按当前自车加速度计算反应位移及结束速度；`<0` 回退 0.4；与 `brake_reaction_time_sec`（hard_stop）无关 |
| 减速度增益 | `lon_brake.decel_gain` | **1.2** | `a_req` 算出后再乘；补偿执行器偏软。`≤0` 当 1.0 |
| 安全距离内制动下限 | `lon_brake.inside_safety_dist_min_decel_mps2` | **3.0** m/s² | 当前车距≤按自车速度查表的 d_s 时，领航车和普通前向障碍的命令强度至少为此值；低速停车保持同样生效，更强制动保留，最终受车辆能力上限约束 |
| 制动释放斜率 | `lon_brake.release_jerk_mps3` | **10** m/s³ | TrajectoryTracking 中避让 FSM 仍 ACTIVE 时，命令变小（含本帧无制动）从上一帧**实际下发**值按此斜率下降；加大不限；回 IDLE 立即释放；与上次下发间隔 >0.5s 或时间回退不做斜率；`≤0` 关闭 |
| 制动释放保持 | `lon_brake.release_hold_frames` | **2** 帧 | ACTIVE 期间制动需求消失（为 0）时，先原值保持上一帧实际下发值这么多帧，再按释放斜率下降；从最近一次有正需求的帧起计，保持输出不续计；需求只是变小不保持；回 IDLE 立即释放；`0` 关闭 |

领航车在共用距离查表中统一减0.5m并钳制不小于0：当前低速有效 d_s 为2.5m，普通障碍为3m。风险距离分级、制动距离分母、安全距离内3m/s²命令下限与停车保持释放均使用该目标的有效 d_s。附加释放滞回仍为1m，因此领航车释放距离为3.5m、普通障碍为4m（以外扩后目标最近端判断）。碰撞TTC等独立风险入口继续生效。

智能刹与分类告警 S-DECEL 共用 `ComputeLonBrakeKinematics` 的 **`a_req`**（见 §5.2）：响应时间 `lon_brake.response_time_sec` 默认0.5 s，停车余量按当前相对速度查表。反应期统一采用自车当前沿路径加速度（截断到[−4, 0] m/s²），更新反应位移及结束速度，不区分首次触发/制动已建立；减速提前停车时积分到停车时刻。无效加速度回退旧匀速假设。前车减速时保留相对/刹停两个分支，但两者均使用反应结束后的自车状态。最终需求仍乘 `decel_gain`（1.2），再按原有目标策略、常规或本帧授权的强制动上限限幅。账本 `d_rss_m` 仍单独写RSS，不进入这套分母。

## 1. 入口与外层

每帧：

1. `selected_trajectory`、`lateral_escape_debug` 清零。
2. `UpdateSearchFsm`（C1/C2）。已确认的 IMMINENT/CRITICAL evidence 当帧进入 ACTIVE，不再累计动作进入确认；同帧只更新一次（`begin_search_fsm_update`）。
3. 若 `elka.enabled` 和 `road_departure_upgrade_enabled` 开启，本帧道路偏离证据达到 `max(IMMINENT, elka.min_severity)`，先尝试下面的 ELKA 候选。
4. 非 `ACTIVE`：把 `search_fsm_reason` 写入 `selected.reason`，返回（不写有效轨迹）。

`ACTIVE` 进入后，内层 mode 默认会先被外层置成 `SEARCH`（含刚从 IDLE 进入时）；随后本 Task 再按下面分支改写。

C2 的 `PlanningPathHasImminentCollision`：规划时间轨迹对 **prediction** 做即将重叠（TTC = `planning_collision_ttc_sec`，当前 4 s）。**仅当 `lateral_escape.planning_path_occ_enabled` 为 true** 才再扫 OCC。与 `occ.collision_enabled`（风险任务）独立。buffer = 风险任务 buffer + 按**自车车速**查表的增量：自车 `ego_geometry.collision_buffer_m + planning_ego_buffer_add_m(v)`；障碍物按类型 `collision.{obstacle,truck,vru}_obstacle_buffer_m + planning_{obstacle,truck_obstacle,vru_obstacle}_buffer_add_m(v)`（truck/vru 风险 buffer<0 时基准取 `obstacle_buffer_m`），共用车速轴 `planning_buffer_add_speed_kph`（自车车速 kph），分段线性、两端取端点值、增量 ≥0。增量非负保证 planning clear 不比风险检查宽松（进入/退出迟滞）。默认各速度点取常量，等价原固定值 0.4/0.4/卡车 0.4/VRU 0.8。

仅当本帧没有 IMMINENT/CRITICAL evidence 时，规划 clear 才累计退出确认。
风险重新出现、规划轨迹缺失或规划仍碰撞都清零计数；连续3帧满足无高风险且规划clear才退出。

### ELKA 优先候选

道路偏离证据的当前车身报警与未来越界预测独立。升级开关开启时，用当前/预测车身包围盒粗筛硬道路边界（以及开关允许的 OCC 护栏），再按原有 yaw-rate 预测轮廓计算最早 TTC；不再要求当前车身先进入报警余量。当前报警或预测命中均参与原连续帧确认，TTC 仍按 `elka.prediction_*_ttc_sec` 分级；关闭升级后不跑此预测，保留当前 WARNING 报警。统一车身膨胀和报警/升级余量保持各自配置。

ELKA 和普通搜索共用前置 `lat_search_space`、LEAD 参考线和下游 Tracking。
道路边缘、护栏（含 OCC 护栏）与静态障碍物共用 `[车尾 - 5 m, 车头 + max(front_window_min_m, |v| × 3 s)]` 空间窗口；边界采样的 x 粗筛也覆盖该范围。动态障碍物用 `[车尾 - 5 m, 车头 + max(front_window_min_m, |v| × 0.5 s)]` 近场窗口及相对运动补偿，debug 的 `window_front_m` 表示动态障碍物窗口；`front_window_min_m` 默认 5 m，可配置。
道路占用在固定 `occupied_boundary_buffer_m` 外，增加 `occupied_boundary_closing_time_sec × max(0, v_closing)` 的动态余量（时间默认 0.5 s，设 0 关闭）。左/右边界分别只使用牵引车左/右前角点，角点速度为 `(vx - yaw_rate*y, vy + yaw_rate*x)`，沿边界局部朝外法向投影得到接近速度；样本沿法向向道路内侧移动后再投影到 LEAD。边界点倒序不影响方向，向内移动越过 LEAD 后仍保留原左右归属；无有效运动数据或线段方向时只用基础余量。OCC 护栏多边形的轮廓不是护栏朝向（端盖、斜边会把纵向车速算成接近速度），其样本统一用多边形顶点主轴作为切向；主/次轴散布比 < 3 视为无主轴，只用基础余量。该余量作用于搜索空间，报警、升级及碰撞余量保持原配置。
ELKA 每帧重新选择当前可通行区间内最接近 `elka.target_l_offset_m`（默认 0）的 l；空间放开时目标随之靠近参考线，不锁定上一帧目标。允许零横移时只纠正航向，普通避撞搜索的目标保持逻辑不变。
LEAD 或可通行区间缺失、前向参考长度不足时放弃该候选，进入原搜索/制动回退。

- 生成：偏移 LEAD 后，用 Pure Pursuit 每 0.2 s 更新控制量，按当前车速推演 3 s。预瞄距离为 `max(5 m, v × elka.pursuit_lookahead_sec)`（默认 1.5 s；`<=0` 回退 1.0 s）；每帧确定初始匹配位置后，匹配与预瞄索引只向前推进。加长预瞄会让路径 turn-in 更缓、初始曲率与预瞄航向需求下降，代价是收敛略慢。
- 起点：复用现有 stitch 距离 `max(v × 0.1 s, 0.5 m)` 和 `max_stitch_err_m` 门限，接续 l、l′、l″；首次或拼接失效时从当前自车位姿开始。保留现有五次多项式 stitch，增加 Pursuit 采样状态，支持两类路径切换。加载已跟踪的 Pursuit 路径时保留其几何，不重新拟合成五次多项式。
- 起点的目标夹紧（`elka.clamp_start_to_target`，默认 true）：stitch 起点允许领先自车朝目标方向，但**不允许越过偏移目标** `target_l`（夹到 `[min(ego_l,target_l), max(ego_l,target_l)]`，越界时同时清零 l′/l″）。否则车跟不上时起点会逐帧越过目标继续前移，跟踪器读到的横向误差大于真实欠纠量，持续加大转角，叠加执行滞后后表现为回正超调。关闭后回退到“起点落在 stitch 给的位置”。
- 限制：Pursuit 生成时使用 `ego_capability_limits.max_lateral_acceleration_mps2 × 0.95`，为下游弦长曲率校验预留余量；普通搜索和公共动力学校验仍使用完整能力上限，并保持转角、转角速度约束。旧 `elka.max_lateral_accel_mps2` 仅兼容读取。控制量在 0.2 s 内保持，圆弧积分点间距不超过 1 m，供原碰撞检查和实际跟踪使用。
- ELKA 专用增益：Tracking 对 `source == EGO_ROAD_DEPARTURE` 的方向盘角，航向项乘 `elka.heading_err_gain_scale`（conf **0.7**，≤0 关闭），只降低 ELKA 的预瞄航向贡献；速率表仍是硬上限，且只作用于 ELKA，不改变其他横向避让。外发转角不再做额外的 ELKA 一阶平滑，接管帧的变化量由共享速率表单独约束。
- 弯道门控：`planning_monitor.road_departure_curve_gate.*` 用**自车车道中心线**（优先级：完整 `lane_center_<id>` → 规划参考线 `reference_line_<id>` → 4 s 投影 → 道路边界；时间窗 `clamp(v*4 s, 30 m, 40 m)`、子窗 10 m）判弯，而不是道路边界；直道/领航车变道时 R≈∞，不影响 ELKA。弯道内只有“**仅预测通道命中 + 当前车身未越界 + |exceed| < 0.3 m + 越界在弯道内侧（右弯右侧/左弯左侧）**”时，把道路偏离证据压回 WARNING（ELKA 不 arm，HMI 告警保留）；当前车身越界或预测越界较大仍按原逻辑升级。`lane_id` 切换或中心线丢失时保持上一状态，避免接缝假曲率；无任何几何时门控关闭，ELKA 保持原升级逻辑（安全优先）。
  - **半径取 `min(子窗次小 R, 全窗净转角 R)`**：低速时窗口只有 `min_lookahead_m`，子窗样本很少，次小值会随边界/中心线重采样逐帧跳动，导致进入确认被反复清零（`curve_gate=arming`）而恰好错过 ELKA 首帧 arming。全窗净转角对平均曲率单调，取两者较小值在不降低灵敏度的前提下消除该抖动。
  - **`enter_hold_sec` 默认 0**：ELKA 在首个 IMMINENT 帧就 arm 且自身没有确认帧，进入侧的确认时间只会让门控永远晚一步；滞回只保留在退出侧（`exit_hold_sec`）。死区（`enter_radius_m < R < exit_radius_m`）不再清零 `enter_since_sec`，只有持续直道满 `exit_hold_sec` 才清进度。
  - **ego lane id 回退**：主功能车道中心线选择失败（`selected_points=0`）时 `EgoModel::has_ego_lane_id` 为 false，但 EM 仍发布 `lane_center_*`；门控改用距自车最近（考虑中心线被截断在车头、按首段延长算距离）且偏移 ≤5 m 的 `lane_center_<id>`，避免退化到抖动的道路边界。
  - **压制发生在 min_alarm_hold 之后**：告警保持会把上一帧的 `predicted_ttc_sec` 回填，若只压 raw 结果，保持窗内的帧仍可能升到 IMMINENT 再次 arm ELKA。`TriggeredIssueHold` 同时保留 `current_body_hit` / `exceed_m`，因此保持帧不会被误判成“小越界”而压掉真实的车身越界。
  - 门控状态发布到 debug（`road_departure`：`gate_active` / `radius_m` / `arming_sec` / `geometry_source` / `inside_side` / `capped` / `cap_reason`），issue reason 也带 `curve_gate=...` 与 `r=..m`。
- 校验：通过 `EvaluateLateralEscapeOptionWithDynamics` 的可选已生成路径入口，完整复用现有碰撞与动力学检查；不叠加第二次横移。障碍物过滤、buffer、距离上限、运动/静物时间上限均保持原样，3 s 仅指候选生成时域。
- 选择：通过则直接发布，保留共享 FSM 和纵向刹车/停稳保持；不因存在其他碰撞风险而跳过 ELKA 校验。失败则搜索其他目标 l，不能被“仅道路偏离”挡在 BRAKE_ONLY，也不重新 HOLD 已被拒绝的 ELKA 路径；其拼接起始状态仍可用于普通搜索。
- 门限：首次进入仍要求当前道路偏离至少 IMMINENT，WARNING 或历史证据不能开启新一轮 ELKA。成功接管且 followed Pursuit 有效后，只要共享 FSM 仍为 ACTIVE（包括 WARNING、证据暂缺或等待退出确认），每帧更新目标 l，并从原 stitch 起点生成完整 3 s 路径。续规划保持当前风险等级，不补造 IMMINENT 证据；FSM 正常退出、跟踪丢失、开关关闭或候选失败后清除 ELKA 状态。校验失败进入原搜索回退，不 HOLD 被拒绝的路径；原路径确有碰撞且无替代路径时仍保留制动兜底。`elka.target_l_slew_mps`、`centerline_fallback`、`evidence_hold_sec`、`max_active_sec` 保留配置解析兼容。取消固定接管超时，交还由主功能安全确认决定；可选完成退出保留，实际 Stanley 控制器及其周期不变。
- 前向有效性：HOLD 回填拒绝末端已到达自车或落在自车后方的旧路径；跟踪器拒绝不足以覆盖当前航向预瞄距离的路径，不再把耗尽的路径末点当成有效跟踪点。

ELKA、道路偏离升级和控制权限仍由各自配置开关控制。

## 2. ACTIVE 内分支（与 Cn 对应）

判定顺序与状态机文档一致；下面是代码落地动作。

### 2.1 C4 → BRAKE_ONLY（前向仅刹）

`FindFrontBrakeOnlyEvidence` 为真则：

- 清 `followed_escape`、`stitch_`
- `mode = BRAKE_ONLY`
- `FillIntelligentLonBrake`：沿**自车预测时间轨迹**几何削速，`type = BRAKE`

C4 的三个入口（与状态机一致）：

- 存在 `severity ≥ IMMINENT`、`EvidenceDirection == FRONT` 的证据，且 `v ≤ low_speed_front_brake_only_kph`。
- 存在 `severity ≥ IMMINENT` 的目标证据，目标当前中心在自车前杠前方，且当前车身横向 overlap `≥ front_critical_overlap_brake_m`。支持 `ObstacleCollisionDetails` 和 `ObstacleNearDetails`，不要求证据方向为 FRONT，因此车头前方的 SIDE_VRU 也受此门限约束。
- 存在 `severity ≥ IMMINENT` 的 `ObstacleCollisionDetails`，目标预测碰撞在牵引车 `FRONT / FRONT_LEFT / FRONT_RIGHT`，且 `collision_info.future_overlap_valid`、`future_lateral_overlap_m ≥ future_front_overlap_brake_m`（默认 0.5 m）。该分支位于当前重叠分支之后、HOLD/SEARCH 之前；命中清理 followed/stitch 并输出 BRAKE_ONLY。

未来重叠沿用下面的横向投影交集公式，但将自车、障碍物位姿同时替换为产生该次碰撞的时刻位姿。`PredictionObstacleCollisionTask` 计算并保存到 `collision_info`；PREDICTED/YAW_RATE 两套自车轨迹合并时，指标随最终选中的较早碰撞一起保留。静态目标使用其当前固定位置与未来自车位置。使用原始车身尺寸，不膨胀碰撞 buffer；指标是整车横向投影交集，不是接触点或实际多边形交集宽度。仅当前碰撞、挂车碰撞或无效几何不产生有效指标。调试 JSON 的 `prediction_obstacles[].collision_info` 同步输出这两个字段。

overlap：

```text
dx, dy = obstacle.xy - ego.loc_xy
x_body = dx*cos(ego.loc_heading) + dy*sin(ego.loc_heading)
y_body = -dx*sin(ego.loc_heading) + dy*cos(ego.loc_heading)
heading_rel = obstacle.heading - ego.loc_heading
half_y = (|length*sin(heading_rel)| + |width*cos(heading_rel)|) / 2
overlap = min(ego_half_width, y_body + half_y)
        - max(-ego_half_width, y_body - half_y)
# x_body >= ego_front_offset_m，overlap >= 门限时只刹不横搜/跟随
```

半宽优先用本帧 `lateral_free_l.ego_half_width_m`，否则配置，再否则 1.3 m。
目标优先取 processed 当前位姿，否则原始目标；缺失/无效目标不按此重叠分支命中。
此处计算当前车身横向投影区间的交集，不使用避让路径 `SL_l`，也不膨胀碰撞buffer。

### 2.2 横向动作准入（C8）

C4 和 ELKA 分支之后、首次 HOLD/SEARCH 之前检查；风险分类与升级不变。

- 明确的 `IMMINENT+` 侧向碰撞、`SIDE_SQUEEZE / SIDE_VRU` 允许横向搜索。
- 仅前向 `IMMINENT+` 时，先计算现有智能制动请求，再由
  `EvaluateBrakingPathCollision` 沿未叠加 SG 横向避让的主路径复核。
  使用同一个制动值，响应延迟取纵向配置与车辆能力反应时间的较大值；
  延迟期间保留正向加速度，随后匀减速至停止，并继续检查停止后的占用。
- 时域至少覆盖原风险 TTC、规划检查时域和停车过程。动态障碍物预测和
  路径长度须完整覆盖，缺失或不足返回未知，不通过外推证明制动失败。
- 只有有效复核仍碰撞才允许首次横搜；制动可避免或复核未知均仅制动。
  无前向紧急证据、无侧向准入的 WARNING 不得启动横搜。
- 当前整个位于整车后杠后的目标不参加该检查；剩余碰撞结果中的
  REAR/REAR_LEFT/REAR_RIGHT 接触也不作为前向制动失败依据。
  后方风险仍由原风险任务监控，不能单凭后车追尾风险启动横向逃逸。
- 已实际跟踪过的横向避让以及 ELKA 失败后的横向恢复保留连续性，
  继续走原有 HOLD/重搜/退出检查，不因一帧证据消失突然撤销转向。

`BRAKE_ONLY` 每帧复核，允许前向制动从可避免变为仍碰撞后进入 SEARCH。
调试 JSON `lateral_escape.admission` 和响应摘要日志记录准入原因、制动值、
响应延迟、时域、有效性及剩余碰撞目标。此判断不修改风险证据或配置参数。

### 2.3 C5 → HOLD

同时满足：

- `followed_escape.valid`
- `¬ EscapePathHasImminentCollision`（逃逸路径相对规划碰撞尺仍无 imminent；固定 2 s TTC。OCC 受 `lateral_escape.current_escape_occ_enabled`）
- `target_l ∈ lat_search_space`（`TargetLInLatSearchSpace`）

则 `FillSelectedFromFollowedEscapePath`，`mode = HOLD`，可 `ApplyLonBrakeIfNeeded`。

C5 的 `target_l`：**搜索想去的绝对 l**（`sticky_target_l_m`；否则 `ego_l + direction * lateral_shift_m`）。**不要**用限速后的 `current_target_l` 判是否还在缝里，否则 sticky 已出缝时会继续朝非法目标爬。

HOLD 回填铺路径用 `current_target_l`（见 §4.2），不是直接铺到 sticky。

若 followed 填回失败，清 `stitch_`，落入 SEARCH。

### 2.4 SEARCH

否则 `mode = SEARCH`。若因 followed 仍撞或 `target_l` 出缝而重搜，reason 分别记 re-search；并把 `stitch_` 设成 followed 上的 stitch（供后续 selected 携带；当前搜索调用里 `prev_stitch` 仍传空，见 §4）。重搜采样见 §3：有上一拍非 0 sticky 时先评该点，再从该 l 向左右扩，不从 `ego_l` 按最小 `|shift|` 重开。

失败兜底（对应 C6，且尝试过 followed 仍不可填）：

| 条件 | reason 大意 |
|---|---|
| `!free_l.valid` | lat_search unavailable / invalid_reason |
| 无 ego 时间轨迹 | ego time trajectory unavailable |
| `samples` 空 | lat_search_space empty |
| 采样全失败 | no feasible offset |

以上任一：先再试 followed→HOLD；不行则 BRAKE_ONLY + 智能刹。

搜索成功：写 `LATERAL_LEFT` / `LATERAL_RIGHT`，可叠刹；挂最高 severity 证据 ID。**本帧 mode 仍为 SEARCH**；Tracking 横跟成功后 `CaptureFollowedEscapePath`，下一帧才可能 HOLD。

## 3. lat_search 采样

`SampleShiftsFromLatSearch(free_l, 0.2, seed_l)`：

- `free_l.valid == false` → 空。
- 对每个 `lat_search` 区间，把车身中心 `l` 相对 `ego_l` 转成左右偏移：
  - 左 `+1`：`shift ∈` 由 `[l_min - ego_l, l_max - ego_l]` 导出的正偏移
  - 右 `-1`：对称
- 步长 `max(0.1, 0.2)`；从 `lo`（至少一步）扫到 `hi`（含端点）。
- 样本绝对 l：`target_l = ego_l + direction * shift`。去重（同 direction + 同 shift）。

种子 `seed_l`（上一拍搜索 sticky）：

- 来源：`FollowedEscapeTargetL`（`sticky_target_l_m`；否则 `ego_l + direction * lateral_shift_m`）。
- **启用**：`followed.valid` 且 `|seed_l| > ε`（`ε = 0.05 m`，避免把缝合点 `≈0` 当种子）。无 followed / BRAKE_ONLY 清状态 / `|seed|≤ε` → **不启用**，排序与现在一样：`shift` 升序，同 shift 左优先。
- **先评原 sticky**：种子在本帧 `lat_search` 内则插入该绝对 l（即使不在 0.2 m 格子上），距离为 0，排第一。不在缝里 **不评** 非法点，只把种子当排序原点。
- **启用时排序**：`|target_l - seed_l|` 升序（从种子向左右扩）。同距时优先上一拍相对自车的那一侧（`seed_l - ego_l` 的符号）；再同侧则 `shift` 小的先。

`lat_search_available = !samples.empty()`。这只改 SEARCH 试探顺序。C5 HOLD（followed 不撞且 sticky 仍在缝）不变。

## 4. 第一条可行横移

`SearchFirstFeasibleLatSearch`：

1. 自车预测路径 → 搜索用轨迹点（`Collect` + `BuildLateralEscapeSearchTrajectoryPoints`，路程受 `max_consider_path_s_m`）。
2. 障碍多边形：`CollectLateralEscapeObstaclePolygons` 始终收 processed prediction；**仅当 `lateral_escape.search_candidate_occ_enabled` 为 true** 才追加 processed OCC。再 `FilterLateralEscapeObstaclePolygonsForSearch`（走廊重叠；动态目标外推 2 s、静物 3 s，与下面候选碰撞时域对齐）。
3. 截止时刻 = now + 40 ms。
4. 按 `samples` 顺序调用 `EvaluateLateralEscapeOptionWithDynamics`：
   - 几何：LEAD 参考（或预测路径回退）上的 LTCP 式五次 `l(s)` 逃逸 + 清距 / 路沿 / 实线等（`EvaluateEscapeOption`）
   - 候选碰撞：沿 LTCP 路径 `QueryPathCollision`。运动多边形时域 `relative_time ≤ candidate_collision_horizon_sec`（当前 **2 s**）；静物（`!has_velocity`）**3 s**。路程仍受 40 m 帽。窗口内净空 ≤ 0 即否掉该候选，**没有**再加一层 TTC。配置 `<0` 时运动/静物都只受路程帽。
   - 动力学：曲率、横加、转角/转速、挂车铰接与挂车清距（`ValidateLateralEscapeDynamics`）
   - 超时：该候选失败，继续下一个（不停侧）
5. **横加超限则停该侧**：相对 **采样原点**（启用种子则为 `seed_l`，否则 `ego_l`）的 l 增大 / l 减小。该方向上横加失败后，**不再评价该方向上 `|l - 原点|` 更大的点**。另一方向照常。种子自身（`l ≈ 原点`）横加失败不停两侧。碰撞、路沿、实线、转角/转速、挂车、超时**不停侧**。无种子时原点是 `ego_l`，与「停更大 LEFT/RIGHT shift」一致。
   - LTCP 解析横加：`ltcp excessive lateral acceleration`
   - 动力学滚出横加：`lateral acceleration exceeds capability limit`
6. **第一条 `option.valid`** 即采用：写 `selected` 的 direction、`sticky_target_l_m = option.target_l_m`（搜索目标）、stitch、可行性标记。**候选评价仍按一步铺到 `option.target_l` 的完整 LTCP**（几何 / 碰撞 / 动力学）。发出去的点列再按 §4.2 限速到 `current_target_l` 重铺。不再评价后续样本。有上一拍 sticky 且该点仍可行时，第一条就是它，sticky 不跳到缝 `l=0`。

实际碰撞时长还被自车预测轨迹 `ego_predicted_trajectory.max_horizon_sec`（当前 4 s）和路程帽卡住：

```text
运动有效时域 ≈ min(2 s, 40 m / v, 4 s)
静物有效时域 ≈ min(3 s, 40 m / v, 4 s)
```

`lat_search` / `lateral_free_l` 只另占 OCC **铁栏杆**（见 SearchSpaceTask），普通 OCC 多边形不占。SEARCH 静物 3 s 与 SearchSpace 静物路程窗对齐，避免 `lat_search` 看见了、候选 2 s 又看不见。

普通搜索候选传入的 `prev_stitch` 为空；从 ELKA 失败回退时复用上一条已跟踪路径的 stitch。连续避让的 stitch 状态主要经 `selected.stitch` → Tracking → `followed.stitch` 跨帧。

### 4.2 `current_target_l` 限速

搜索 `target_l`（sticky）可以帧间跳变；真正铺路径、给 Stanley 跟踪的是限速后的 `current_target_l`。

```text
v_l = (evidence.severity == CRITICAL) ? target_l_slew_escape_mps : target_l_slew_mps
      （evidence = HighestSeverityEvidence；CRITICAL → 紧急档，否则舒适档。对应速度 ≤0 则退回另一档；两档都 ≤0 则 current = target）
dt  = clamp(本帧时间戳差, 0.05, 0.2)；无效则 0.1
start = 上一拍 current（无则 ego_l）
current = start + clip(target_l - start, ± v_l·dt)
路径终点 = current；lateral_shift_m = |current - ego_l|
候选 ID 仍用搜索 target_l / sticky，避免每帧改 ID
```

规则：

1. **搜索仍评完整 `target_l`**。限速只作用在选中之后要发出去的路径，以及 HOLD 回填。
2. **必须按 `current` 重铺**。只改 sticky、沿用搜索点列等于没限速。
3. **起步**：本轮还没有 current（清 followed / BRAKE_ONLY 后再搜）从 `ego_l` 起步，同一帧走一步限速，避免第一帧跳满。
4. **current 只跟 sticky `target_l` 和 `|dl/dt|` 有关**：朝 sticky 限速靠近，不夹 `lat_search`，也不做同侧回收瞬移。current 可以暂时出缝。
5. **C5 / C7 仍看 sticky `target_l`**。sticky 出缝 → 重搜新 target，current 从当前位置朝新目标限速（可反向）。
6. 触发证据 `severity == CRITICAL` 用 `target_l_slew_escape_mps`，否则用 `target_l_slew_mps`。

`FollowedEscapePath` / `SelectedTrajectory` 同时存 sticky 与 current。Tracking 捕获两者；BRAKE_ONLY / 清 followed 时 current 一起清。

### 4.3 碰撞对象与时域

本 Task（含外层 C2）用到的路径碰撞有三处，对象和时域不同。prediction 始终参与；OCC 各用自己的开关，互不影响。`lat_search` / `lateral_free_l` 另算，只占 OCC 铁栏杆，不占普通 OCC（见 SearchSpaceTask）。

| 检查 | 入口 | 对象 | 时域 | 否决方式 |
|---|---|---|---|---|
| 规划即将碰撞（C2） | `PlanningPathHasImminentCollision` | 规划时间轨迹 vs processed prediction；OCC 受 `lateral_escape.planning_path_occ_enabled` | `planning_collision_ttc_sec` = **4 s**（`<0` 退回 2 s） | TTC 内即将重叠即规划不清 |
| 当前逃逸即将碰撞（C5） | `EscapePathHasImminentCollision` | 正在跟的逃逸路径（或本帧 guardian 预测）vs 同上；OCC 受 `lateral_escape.current_escape_occ_enabled` | 代码 `kDefaultImminentCollisionTtcSec` = **2 s** | TTC 内即将重叠则不能 HOLD |
| SEARCH 候选清障 | `ComputeClearanceToPolygons` → `QueryPathCollision` | LTCP 候选路径 vs Collect 多边形（prediction 必收；OCC 受 `lateral_escape.search_candidate_occ_enabled`） | 运动：`candidate_collision_horizon_sec` = **2 s**；静物：代码 **3 s**（`relative_time` 帽；配置 `<0` 关闭） | 窗口内净空 ≤ 0 即该候选失败，**不再套一层 TTC** |

SEARCH 有效时长还被路程帽和自车预测轨迹长度卡住：

```text
运动 ≈ min(candidate_collision_horizon_sec, max_consider_path_s_m / v, ego_predicted_trajectory.max_horizon_sec)
     = min(2 s, 40 m / v, 4 s)
静物 ≈ min(3 s, 40 m / v, 4 s)
```

OCC 风险任务用 `occ.collision_enabled`，FreeSpace 静态 OCC 用 `freespace.occ_enabled`，都不在本 Task 内，也不和上表三处共用。

## 5. 纵向智能刹

### 5.1 何时叠刹 / 纯刹

`ShouldCoupleLonBrake(lat_search_available)`：

- 无任何 `≥ IMMINENT` 风险 → 不叠刹（预测障碍账本还要求 `is_debug_obstacle == 1` 且 `fusion_state ≠ 8` 才能进 IMM+，见 PredictionObstacleProcessTask §1.1）
- 有前向类 IMM+（`FRONT_*` / `PLATOON_LEAD_FCW`，或方向 FRONT）→ 叠刹
- 否则（纯侧向 IMM+）：仅当 `!lat_search_available` 才叠刹，且减速度下限 2 m/s²

`ApplyLonBrakeIfNeeded`：在已有横向点列上 `ApplyBrakeAlongGeometry`。  
`FillIntelligentLonBrake`：几何取自车预测时间轨迹，`type = BRAKE`。

侧向挤压附加分离制动：仅考虑 `SIDE_SQUEEZE ≥ IMMINENT`、同向且目标最前端超过自车最前端的目标。按当前车身纵向投影范围和纵向速度，分别计算自车匀速时的剩余并行时间 `T0`，以及自车以 −3 m/s² 减速至停车时的剩余并行时间 `T3`；目标保持当前纵向速度。只有 `T0 > 2 s` 且 `T3 < T0` 才附加 −3 m/s²，否则不附加。已完全纵向分离时并行时间为 0；同速不分离时为无穷。该附加量逐帧重算，不再用至少 1 s 锁存或原规划路径是否清空延长；其它制动来源及最终能力限幅保持原逻辑。

### 5.2 减速度

`a_req` 在 `common/risk/lon_brake_decel.h` 的 `ComputeLonBrakeKinematics`。分类告警和智能制动统一通过 `ComputeObstacleLonBrakeKinematics` 取得沿参考路径的输入：障碍物速度读取绝对 `SL_s_dot`，加速度为新切向估计沿障碍物位置路径切线的投影，自车速度和当前加速度沿自身位置的路径切线投影。投影无效时，速度和加速度一致回退到自车航向。分类告警 `GradeTtcAndDecelProximity` 用同一个 **未夹上限** 的 `a_req` 去比 3 / 5。

避撞式（正值 m/s²），分母是安全距不是 RSS：

```text
v_lead = max(-2, SL_s_dot)               # 障碍物沿路径的绝对速度；投影无效时用航向回退
v_rel  = max(0, v_ego_s - v_lead)         # 自车沿自身位置路径切线的速度
d_s    = LonBrakeSafetyDistM(v_rel, lon_brake.safety_dist_speed_kph, lon_brake.safety_dist_m)
         # 默认 0–40 km/h → 2.0 m，60–80 → 3.5 m；表空/不等长则回退 RssSafeDistanceBufferM
a_lead = clamp(a_t·cos(θ_motion - θ_path), -7, 0)  # 无加速度/非有限/死区<0.3 → 0；加速不减 req
b_l    = -a_lead；t_r = lon_brake.response_time_sec（0.5）
# 自车响应阶段：使用当前沿路径加速度 a_ego，不区分首次/持续制动。
# a_ego 非有限则回退0；否则截断到[-lon_brake.response_decel_credit_cap_mps2, 0]（默认[-4, 0]）。
# 位移和结束速度均使用同一截断加速度；负加速度提前停车时，t_e截到停车时刻。
t_e = min(t_r, v_ego_s / -a_ego) if a_ego < 0 else t_r
s_e = v_ego_s * t_e + 0.5 * a_ego * t_e²
v_e = max(0, v_ego_s + a_ego * t_e)
# 前车保持原有仅考虑减速的策略，反应期停车后不倒退。
T = v_lead / b_l if b_l > 0 and v_lead > 0 else infinity
t_l = min(t_r, T)
s_l = v_lead * t_l - 0.5 * b_l * t_l²  # 非刹车前车不含二次项
v_l = max(0, v_lead - b_l * t_l)       # 非刹车前车保持原速度，含原有负速度输入
v_rel' = v_e - v_l
closing = s_e - s_l
# 非刹车目标仍不因响应期拉开额外放大可用空间，保留原有保守策略。
room = gap - d_s - (closing if T < infinity else max(0, closing))
s_brake = clamp(room, 0.1, 100)
a_kin = max(0, v_rel')² / (2 * s_brake)
a_req = a_kin + b_l
if T < infinity and (T <= t_r or v_rel' <= 0 or (room > 0.1 and 2*room/v_rel' > T - t_r)):
  s_stop = max(0.1, gap + v_lead²/(2*b_l) - d_s - s_e)
  a_req = v_e² / (2*s_stop)
a_req *= decel_gain                     # 仍为1.2，不随本次模型修改调整
s_brake_at_min = room <= 0.1            # 与需求使用同一反应位移
# 前车停车边界两分支连续；自车反应期间停车后不产生负速度或倒退位移。
gap    = FrontHardBrakeGapM               # 轮廓角点加边上 0.5 m 采样，取 sqrt(s^2+l^2) 最小的点，间隙为该点 s − 自车前沿 s；无可用轨迹用车身纵轴。预处理缓存，风险/制动/软 TTC 共用，不用未来重叠 path_s

# 仅智能刹命令
a_max = 车辆制动能力幅值（无效时回退 5）
a = a_req
if s_brake_at_min and v_ego > 1:
  a = max(a, lon_brake.inside_safety_dist_min_decel_mps2)  # 默认3，不再直接覆盖为 a_max
# 后续仍保留非有限值兜底、近距下限、单目标速度优势限幅以及能力限幅。
# 有效零需求在无下限介入时保持0；最终正需求至少 max(2, min_decel)，最高 a_max。
d_s_ego = LonBrakeSafetyDistM(v_ego, lon_brake.safety_dist_speed_kph, lon_brake.safety_dist_m)
if gap <= d_s_ego:
  a = min(a_max, max(a, lon_brake.inside_safety_dist_min_decel_mps2))  # 默认至少3
# 前向车辆：当前/预瞄速度优势均满足门限时，对单目标命令限幅，不改变 a_req
dv = v_lead_s - v_ego_s
dv_preview = dv + min(a_lead_s, 0) * lon_brake.mild_brake_preview_time_sec
if 运动学及速度/加速度有效 and dv > 1.5 and dv_preview > 1.5:
  a = min(a, lon_brake.inside_safety_dist_min_decel_mps2)
```

速度优势门限为 `lon_brake.mild_brake_speed_advantage_mps`（默认1.5m/s），预瞄默认2s。
该规则直接限制单目标制动，包括距离触底产生的最大制动，不附加 `a_req <= 3` 条件。
加速度使用纵向投影后的原始有效估计，不使用 `a_req` 的死区/截断值；自车按当前速度保持，目标正加速度不计。
缺少有效速度/加速度时保留原需求，原本小于3的需求不增加。日志记录目标、当前/预瞄速度优势及限幅前后命令。
前车任务将所有已确认目标写入账本，代表报警仍按严重度/TTC选取并排在首位；响应层对参与制动的各前向证据分别限幅后取最大值，另一危险目标可以继续请求更强制动。

运动学/gap 无效或计算结果非有限 → 命令用能力上限；安全距离外，有效零需求不回退最大制动，
也不被聚合后的正值下限重新抬高。安全距离内即使低速、同速或已停住，已介入的前向制动仍至少请求3m/s²，
原始风险诊断 `a_req` 保持不变。停车保持使用当前目标车距重新判断此下限，不用历史TTC/距离；目标清除确认及释放滞回沿用原规则。
`min_decel`：有前向 WARNING 或以上证据为 0，
否则保留侧向仅刹下限 2；侧向无可行空间的兜底制动仍按原逻辑保留。
不增加 jerk 或释放速率限制。`d_rss_m` 仍按 RSS 写入 FRONT 证据，不参与 `a_req`。

### 5.3 沿几何削速

`ApplyBrakeAlongGeometry`：保持路径形状，按 `s(t) = v t - ½ a t²`（停住后钉在停车点）重采样位置，写 `v`/`a`。

## 6. followed 与下游

| 角色 | 行为 |
|---|---|
| 本 Task | 读 `followed_escape`；HOLD 填回；BRAKE_ONLY / 失败时 `clear_followed_escape_path` |
| Tracking | 横向类型且 Stanley 跟踪成功 → `CaptureFollowedEscapePath`；失败或非横向 → clear |
| 捕获内容 | 点列（世界系原点）、direction、shift、sticky `target_l`、`current_target_l`、stitch、减速度 |

`FillSelectedFromFollowedEscapePath`：把 followed 变回当前帧下的 `SelectedTrajectory`（含坐标变换）。细节在 `escape_predicted_trajectory.cc`，改捕获/回填规则时同步改那里与本文件。

Tracking 读 `selected` 出转向/减速；本 Task **不**写 `GuardianOutput`。

## 7. 与 SearchSpaceTask 契约

只消费：

- `lateral_free_l.valid` / `invalid_reason`
- `lat_search_space`、`ego_l_m`、`ego_half_width_m`（半宽也用于 C4 overlap）

不重算 occupied/passable。`lat_search` 空或无效 → SEARCH 失败走刹（或 HOLD 旧 followed）。

## 8. 过期说明

不以旧五档开盒、`TrajectorySearchSpace` 档位开关、warning_only 为准。以本文件 + 状态机文档为准。


### L4-47189 制动需求修正验证（2026-11-26）

仅调整无空间时的命令选择：公式需求优先，配置下限兜底，不改变运动学公式、
风险升级或轨迹碰撞检查。改前制动路径测试2/2、停车保持测试1/1通过；
改后制动路径测试3/3、停车保持测试1/1通过。新增覆盖FRONT_VEHICLE、FRONT_VRU、
PLATOON_LEAD_FCW：小/零公式需求在无空间时取3，可配3.5；公式需求3.84不被压低，
大需求及静止目标仍可限幅到5。原无效净距最大制动兜底、非近距零需求释放继续通过。
已有frame381回归由5改为3后，制动路径仍通过前侧碰撞检查，无需横向避让。
运行组件构建成功；L4-47189整包以及真实急刹/切入安全回归尚未执行，
不可仅凭这些单测认定实车风险已闭环。

## 条件式最大制动放大（2026-11-27，默认关闭）

`lon_brake.strong_brake.enabled=false` 保留现有行为。开启后仍先完成普通
选轨、制动聚合与保持逻辑；只有最终为纯纵向 `BRAKE`、当前前向
`IMMINENT+` 证据的有效公式需求超过普通上限时，才申请本帧额外上限。
不修改普通车辆能力、停车距离、风险触发条件或较快目标的温和制动策略；
不用于主动避让转向，也不将无效运动学的最大制动兜底升级。

按以下顺序短路执行，且各条件必须属于同一个有额外需求的目标：

1. **当前真实横向交叠宽度严格 >0.5 m**。当前目标框须与主行驶路径的
   前向走廊真实相交；宽度使用真实目标尺寸和自车半宽，不计 ego、目标、
   区域或碰撞 buffer，不是覆盖率百分比。仅未来预测切入不满足。
2. **道路、领航车历史路径、规划路径在统一检查距离内的平均半径严格
   >1000 m**。检查距离 `L = min(curvature_lookahead_m, 反应距离 + 制动距离)`，
   默认最大30 m；使用本次候选下发幅值（5.2按5.2计算，不统一按5.5）、
   当前速度及与后向评估一致的反应延迟。延迟内仅保留正加速度，不假定
   当前已测减速度持续；制动距离使用延迟结束速度的平方除以两倍候选幅值。
   各路径从自车投影位置向前取同一个 L，沿几何弧长积分 `|kappa|` 后
   除以 L，再取倒数；不是左右曲率有符号平均，也不直接平均半径。
   直线半径为无穷大，通过；任一路径缺失、无效或不足 L 不通过。
   不以输入路径现有长度缩短 L，不外推补齐，不用某一路径替代其他来源。
3. **雨刷未明确指示雨天**。`wiper_valid` 有效且为正在工作/停车扫动、
   手动/自动低高速、点动/清洗等状态时立即拒绝放大；OFF、AUTO_OFF、
   MANUAL_OFF 不作为工作状态。没有有效雨刷信息不额外否决，但不是
   已确认无雨。不能只比较非零，也不沿用湿滑检查仅高速档的持续计时。
4. **只有前三项全部通过，才对最终候选做一次完整4秒后向检查**。
   仅检查当前车框后缘达到自车尾部或更后方的 VEHICLE 目标，包括后左、
   后右；车框范围不带 buffer，连接挂车时使用挂车尾部纵向边界。
   前方领航车及其他无关前向目标不参与此检查的时间戳、覆盖或碰撞否决。
   使用实际制动幅值、较保守的反应延迟及牵引车/挂车车身，停车后保持
   静止继续检查至4秒。该检查关闭后方距离忽略区，不允许 yaw-rate
   relief 抵消主预测后碰；感知过期、未对齐、相关预测不足或挂车几何
   不可用等均为未知。后碰或未知只拒绝额外上限，原普通制动不变。
   既有侧挤回退的最多3秒后向检查及未知时行为不变。

不新增虚拟目标排除、置信度、跟踪点数、时间跨度、运动状态或确认等待。
静止目标、虚拟测试目标沿用原有风险规则参与。允许后按实际需求下发，
如5.2对应−5.2，超过5.5才截至−5.5，不是条件满足就固定给−5.5。

`SelectedTrajectory.strong_brake` 记录允许幅值、对应目标、帧序号/时间、
真实交叠、实际检查距离 curvature_check_distance_m、三个平均半径、后向是否执行及拒绝原因。最终 tracking 仅对
本帧匹配的纯纵向命令放宽限幅；下一帧未授权、目标变更或保持/释放路径
都不能残留超普通上限的权限。直线的无穷半径在 JSON 数值中为 `null`，
需结合已通过条件/原因区分直线和未评估。

配置初值为最大幅值5.5、交叠0.5 m、前视30 m、半径1000 m、后向4 s。
输出扩展不等于车型实际能力或防侧翻保证，平均曲率也不能排除局部急弯；
雨刷未工作不证明路面附着足够。实际开放需在验证过的车辆及工况内进行。
本次不自动开启运行开关或替换 output 库。

### 当前自车加速度参与需求计算（2026-11-27）

首次触发和持续制动统一按当前状态计算，不新增制动建立状态机。该模型假定
当前测得的自车沿路径加速度在响应时间内持续，但负值最多计入
`response_decel_credit_cap_mps2`（默认4.0 m/s²）：−6按−4、−2仍按−2，
正加速度按0处理，位移与结束速度都使用截断值，避免瞬时大减速度过度降低需求。这不是执行器保证。输入健康
控制仍保留，非有限及正加速度回退旧匀速假设；不额外计入正加速造成的需求增量。停车余量、响应时间、需求增益及命令上限均未调整。

443帧记录的近似纵向输入（14.775595 m/s、−4.226944 m/s²，目标
−0.256392 m/s、净距24.268454 m）单独代入，原始需求约由10.39降至
7.52 m/s²（当前加速度按−4计入），仍高于5.5；这不是整包回放结果，也不意味着应将此帧强行
调成舒适制动。强制动资格/后向安全评估的候选轨迹仍保持原有更保守的
响应段模型，不借本次需求公式调整降低这些门限。
